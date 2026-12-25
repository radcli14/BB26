"""Drive a simulated RoboRana around and measure how well the Kalman filter follows it.

    pip install numpy mujoco-core
    python tests/simulate.py [robots] [equations|mujoco|both]

The simulated robot is made different from the filter's model on purpose: other motor and friction values, a
heavier rotor, a finer time step, a tilted sensor, a sloping floor, vibration, magnetic distortion from
the motors, command lag and lost samples. It is still MuJoCo, so the real robot will do worse.
"""
import math
import sys
import time
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))
import roborana as rr  # noqa: E402
from kalman import KalmanFilter, wrap  # noqa: E402
from models import EquationModel, MuJoCoModel  # noqa: E402
from tracker import take  # noqa: E402

DT = .01
#        seconds, left, right
DRIVE = [(2, 0, 0), (2, .5, .5), (1, 0, 0), (1.5, -.5, .5), (.7, 0, 0), (2, 1, 1), (.7, 0, 0), (1.5, .5, -.5),
         (.7, 0, 0), (2, -.5, -.5), (1, 0, 0), (2.5, .5, .5), (.6, .5, -.5), (2, .8, .8), (1, 0, 0), (1.2, -.5, .5), (3, .5, .5), (2, 0, 0)]


def soft_start(plan, step=.05):
    """The command every 10 ms, raised in steps like ramp() in the sketch. Drives and stops as in plan."""
    out, a = [], [0., 0.]
    for u in plan:
        for i in (0, 1):
            if u[i] == 0:
                a[i] = 0.
                continue
            a[i] = 0. if a[i] * u[i] <= 0 else a[i]
            a[i] = u[i] if abs(u[i]) <= abs(a[i]) + step else math.copysign(abs(a[i]) + step, u[i])
        out.append((round(a[0], 2), round(a[1], 2)))
    return out


def drive(seed, soft=True):
    rng = np.random.default_rng(seed)
    sim = MuJoCoModel(timestep=.001)
    m, d, mj = sim.m, sim.d, sim.mj
    p = dict(torque=rr.STALL_TORQUE * rng.uniform(.6, 1.2), kr=rr.NO_LOAD_SPEED * rng.uniform(.75, 1.1),
             kl=rr.NO_LOAD_SPEED * rng.uniform(.75, 1.1), bearing=rng.uniform(.002, .015), tyre=rng.uniform(.4, .9))
    sim._set(*p.values())
    m.dof_armature[[sim.jr, sim.jl]] = 3e-4
    slope, way = math.radians(rng.uniform(0, 1.5)), rng.uniform(0, 2 * math.pi)
    m.opt.gravity[:] = [9.81 * math.sin(slope) * math.cos(way), 9.81 * math.sin(slope) * math.sin(way), -9.81 * math.cos(slope)]
    mj.mj_resetData(m, d)
    d.qpos[:] = sim.rest
    tilt = np.radians(rng.normal(0, 1, 3))                          # shield not quite level or square
    mount = np.eye(3) + np.array([[0, -tilt[2], tilt[1]], [tilt[2], 0, -tilt[0]], [-tilt[1], tilt[0], 0]])
    ba, bg = rng.normal(0, .08, 3), rng.normal(0, .004, 3)
    dip, north = math.radians(-57), rng.uniform(-3, 3)              # Madrid-like field, uT
    field = 45 * np.array([math.cos(dip) * math.cos(north), math.cos(dip) * math.sin(north), math.sin(dip)])
    motor_field = rng.normal(0, 3, 3)
    lag = rng.uniform(.015, .035)
    base = m.body("chassis").id
    r = rr.Robot().sensor + rng.normal(0, .003, 3)
    vel, acc = np.zeros(6), np.zeros(6)
    plan = [(sum(s[0] for s in DRIVE[:i]), (s[2], s[1])) for i, s in enumerate(DRIVE)]
    want = lambda t: next((u for a, u in reversed(plan) if t >= a), (0, 0))
    table = [want(k * DT) for k in range(int(sum(s[0] for s in DRIVE) / DT) + 2)]
    table = soft_start(table) if soft else table
    at = lambda t: table[max(0, int(t / DT + 1e-6))]
    lp_a, lp_g = np.array([0, 0, 9.81]), np.zeros(3)                # the chip's 62.5 Hz and 32 Hz filters
    ka, kg = 1 - math.exp(-2 * math.pi * 62.5 * .001), 1 - math.exp(-2 * math.pi * 32 * .001)
    truth, samples, prev, freq = [], [], None, rng.uniform(20, 140, 3)
    for k in range(int(sum(s[0] for s in DRIVE) / DT)):
        for i in range(10):
            t = k * DT + i * .001
            d.ctrl[:] = at(t - lag)
            mj.mj_step(m, d)
            R = d.xmat[base].reshape(3, 3)
            w = R.T @ (R @ d.qvel[3:6])
            p_s = d.qvel[:3] + R @ np.cross(w, r)
            a = (p_s - prev) / .001 if prev is not None else np.zeros(3)
            prev = p_s.copy()
            shake = .6 * np.sin(2 * np.pi * freq * t + [0, 1, 2]) * (np.abs(d.qvel[[sim.jr, sim.jl]]).max() > .3)
            lp_a += ka * (R.T @ (a - m.opt.gravity) + shake - lp_a)
            lp_g += kg * (w - lp_g)
        yaw = math.atan2(R[1, 0], R[0, 0])
        c, s = math.cos(yaw), math.sin(yaw)
        truth.append([d.qpos[0], d.qpos[1], yaw, d.qvel[0] * c + d.qvel[1] * s])
        u = at((k + 1) * DT)
        running = np.abs(d.ctrl).max()
        if rng.random() < .01 and k > 5:                            # 1% of samples never arrive
            samples.append(None)
            continue
        samples.append(((k + 1) * DT + round(rng.uniform(0, .001), 3), u,
                        mount.T @ lp_a + ba + rng.normal(0, .1, 3), mount.T @ lp_g + bg + rng.normal(0, .006, 3),
                        mount.T @ (R.T @ field) + motor_field * running + rng.normal(0, .5, 3)))
    truth = np.array(truth)
    truth[:, 2] = np.unwrap(truth[:, 2])
    return truth, samples, p


def score(model, truth, samples, p, compass=True):
    f = KalmanFilter(model)
    est, took, waiting = [], 0, deque()
    for s in samples:
        if s:
            waiting.append(s)
        if len(waiting) >= 2:                                       # as the tracker does
            t, u, accel, gyro, mag = take(waiting)
            t0 = time.perf_counter()
            f.update(t, u, accel, gyro, mag if compass else None)
            took += time.perf_counter() - t0
        q = f.state()
        est.append([q["x"], q["y"], q["yaw"], q["speed"], q["sd"]["position"]])
    est, v = np.array(est), f.values()
    assert np.isfinite(est).all()
    go = np.abs(truth[:, 3]) > .01
    return [1e3 * np.sqrt(np.mean((est[go, 3] - truth[go, 3]) ** 2)), 1e3 * np.hypot(*(est[-1, :2] - truth[-1, :2])),
            math.degrees(abs(wrap(est[-1, 2] - truth[-1, 2]))), 1e3 * est[-1, 4],
            *[100 * (v[k] / p[k] - 1) for k in p], 1e3 * took / len(samples)]


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    which = sys.argv[2] if len(sys.argv) > 2 else "both"
    models = {"equations": EquationModel, "mujoco": MuJoCoModel}
    models = {k: c() for k, c in models.items() if which in (k, "both")}
    res = {}
    for seed in range(n):
        truth, samples, p = drive(seed)
        if seed == 0:
            print(f"path {np.hypot(*np.diff(truth[:, :2], axis=0).T).sum():.2f} m in {len(truth) * DT:.0f} s, "
                  f"moving at {1e3 * np.abs(truth[np.abs(truth[:, 3]) > .01, 3]).mean():.0f} mm/s")
        for k, model in models.items():
            res.setdefault(k, []).append(score(model, truth, samples, p))
            res.setdefault(k + ", no compass", []).append(score(model, truth, samples, p, False)) if k == "equations" else 0
    print(f"{'rms over ' + str(n) + ' robots':24}{'speed':>7}{'pos end':>9}{'heading':>9}{'own sd':>8} |{'torque':>7}{'kr':>5}{'kl':>5}{'bearing':>9}{'tyre':>6} |{'ms':>6}")
    print(f"{'':24}{'mm/s':>7}{'mm':>9}{'deg':>9}{'mm':>8} |{'error in %':>32} |")
    for k, a in res.items():
        e = np.sqrt(np.mean(np.square(a), 0))
        print(f"{k:24}{e[0]:7.1f}{e[1]:9.0f}{e[2]:9.1f}{e[3]:8.0f} |{e[4]:7.0f}{e[5]:5.0f}{e[6]:5.0f}{e[7]:9.0f}{e[8]:6.0f} |{e[9]:6.2f}")
