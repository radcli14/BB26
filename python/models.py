"""Two interchangeable prediction models for the Kalman filter.

step(S, u, dt): S is 9 x N, one column per sigma point, rows
    v, w, wr, wl           forward speed, yaw rate, right and left wheel speeds (positive = forward)
    torque, kr, kl         stall torque, right and left no-load speeds at a 100% command
    bearing, tyre          bearing friction torque, tyre friction coefficient
u = (right, left) command in -1..1. Returns the new v, w, wr, wl and the displacement dx, dy, dyaw
in the robot's starting frame, as 7 x N.
"""
import math
import re

import numpy as np

from roborana import G, MESHES, ROTOR_INERTIA, URDF, Robot


class EquationModel:
    """Motors with a straight torque-speed line, tyres limited by friction, and a tail ball that scrubs in turns."""
    name = "equations"
    label = "Equations"

    def __init__(self, robot=None):
        self.r = robot or Robot()

    def step(self, S, u, dt):
        r = self.r
        v, w, wr, wl, torque, kr, kl, bearing, tyre = S
        R, b = r.wheel_radius, r.half_track
        # Tail ball dragged sideways in a turn: torque it asks of each wheel
        scrub = tyre * r.tail_load * r.tail_x * R / (2 * b) * np.tanh(w / 0.05)
        damping = torque / (0.5 * (kr + kl))                    # N m per rad/s

        def settle(k, cmd, turn):
            # Speed where the motor torque balances the friction. No command = no pulses = stopped.
            if cmd == 0:
                return np.zeros_like(k)
            s = k * cmd - (bearing * math.copysign(1, cmd) + turn * scrub) * k / torque
            return np.maximum(s, 0) if cmd > 0 else np.minimum(s, 0)
        tr, tl = settle(kr, u[0], 1), settle(kl, u[1], -1)
        # Exact exponential step for the straight (mean) and turning (difference) modes
        Jm = r.mass * R * R / 2 + r.wheel_inertia
        Jd = r.yaw_inertia * R * R / (2 * b * b) + r.wheel_inertia
        em, ed = np.exp(-damping / Jm * dt), np.exp(-damping / Jd * dt)
        tm, td = (tr + tl) / 2, (tr - tl) / 2
        m = tm + ((wr + wl) / 2 - tm) * em
        d = td + ((wr - wl) / 2 - td) * ed
        wr1, wl1 = m + d, m - d
        # The body follows the wheels as fast as the tyres can push it
        grip = tyre * (r.mass * G - r.tail_load)
        dv = np.clip(R * m - v, -grip / r.mass * dt, grip / r.mass * dt)
        dw = np.clip(R * d / b - w, -grip * b / r.yaw_inertia * dt, grip * b / r.yaw_inertia * dt)
        v1, w1 = v + dv, w + dw
        s, yaw = (v + v1) / 2 * dt, (w + w1) / 2 * dt
        return np.stack([v1, w1, wr1, wl1, s * np.cos(yaw / 2), s * np.sin(yaw / 2), yaw])


class MuJoCoModel:
    """The URDF itself, simulated in MuJoCo on a flat floor. One short rollout per distinct sigma point."""
    name = "mujoco"
    label = "MuJoCo"

    def __init__(self, robot=None, timestep=0.002):
        import mujoco                               # optional: see requirements.txt
        self.mj, self.h = mujoco, timestep
        s = re.sub(r"\s*<visual>.*?</visual>", "", URDF.read_text(), flags=re.S)     # MuJoCo doesn't read GLB
        s = s.replace("package://roborana/meshes/", "").replace(
            '<robot name="roborana">',
            f'<robot name="roborana"><mujoco><compiler meshdir="{MESHES}" fusestatic="true"/></mujoco>'
            '<link name="world"/><joint name="base" type="floating"><parent link="world"/><child link="chassis"/></joint>')
        spec = mujoco.MjSpec.from_string(s)
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[50, 50, .1], friction=[.8, .005, .0001], priority=1)
        spec.option.timestep = timestep
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        spec.option.impratio = 10
        for j, forward in (("wheel_right_joint", 1), ("wheel_left_joint", -1)):
            a = spec.add_actuator(name=j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.gaintype, a.biastype = mujoco.mjtGain.mjGAIN_FIXED, mujoco.mjtBias.mjBIAS_AFFINE
            a.gear = [forward, 0, 0, 0, 0, 0]
            spec.joint(j).armature = ROTOR_INERTIA
        self.m = m = spec.compile()
        self.d = mujoco.MjData(m)
        self.jr, self.jl = (int(m.joint(j).dofadr[0]) for j in ("wheel_right_joint", "wheel_left_joint"))
        self.floor = next(i for i in range(m.ngeom) if m.geom_bodyid[i] == 0)
        self._set(.22, 4.36, 4.36, .005, .8)
        self.d.qpos[2] = (robot or Robot()).wheel_radius
        for _ in range(1500):                       # let it settle on its wheels once
            mujoco.mj_step(m, self.d)
        self.rest = self.d.qpos.copy()
        self.rest[:2] = 0
        self.rest[3:7] = self._yaw_quat(0)

    @staticmethod
    def _yaw_quat(a):
        return [math.cos(a / 2), 0, 0, math.sin(a / 2)]

    def _set(self, torque, kr, kl, bearing, tyre):
        m = self.m
        for i, k in ((0, kr), (1, kl)):
            m.actuator_gainprm[i, 0] = torque
            m.actuator_biasprm[i, 2] = -torque / k
        m.dof_frictionloss[self.jr] = m.dof_frictionloss[self.jl] = bearing
        m.geom_friction[self.floor, 0] = tyre

    def _roll(self, s, u, dt):
        d, mj = self.d, self.mj
        self._set(*s[4:])
        mj.mj_resetData(self.m, d)
        d.qpos[:] = self.rest
        d.qvel[0], d.qvel[5], d.qvel[self.jr], d.qvel[self.jl] = s[0], s[1], s[2], -s[3]
        d.ctrl[:] = u
        n = max(1, round(dt / self.h))
        self.m.opt.timestep = dt / n
        for _ in range(n):
            mj.mj_step(self.m, d)
        q, yaw = d.qpos, 2 * math.atan2(d.qpos[6], d.qpos[3])
        c, sn = math.cos(yaw), math.sin(yaw)
        return [d.qvel[0] * c + d.qvel[1] * sn, d.qvel[5], d.qvel[self.jr], -d.qvel[self.jl], q[0], q[1], yaw]

    def step(self, S, u, dt):
        # Sigma points that only differ in position, tilt or bias share a rollout
        out, seen = np.empty((7, S.shape[1])), {}
        for i in range(S.shape[1]):
            key = S[:, i].tobytes()
            if key not in seen:
                seen[key] = self._roll(S[:, i], u, dt)
            out[:, i] = seen[key]
        return out


def load_models():
    """{name: model or None}, plus why MuJoCo is missing, if it is."""
    robot = Robot()
    models, why = {"equations": EquationModel(robot)}, ""
    try:
        models["mujoco"] = MuJoCoModel(robot)
    except Exception as e:                          # not installed, or no build for this board
        why = f"{type(e).__name__}: {e}"
    return models, why
