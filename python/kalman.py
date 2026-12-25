"""Unscented Kalman filter for RoboRana's position and speed.

Inputs are the raw BNO055 readings (all three accelerometer, gyro and magnetometer axes) and the drive
command that was applied. The chip's own fused outputs are not used: they come from the same readings, so
using both would count them twice.

There are no wheel encoders. Speed comes from the motor model corrected by the IMU, and position is its
integral, so position drifts with distance.

States, SI units, robot frame X forward, Y left, Z up:
    v w wr wl          speed, yaw rate, right and left wheel speeds (positive = forward)
    torque kr kl       log of stall torque and of the right and left no-load speeds / their data sheet values
    bearing tyre       log of bearing friction torque and of tyre friction / their starting values
    x y yaw            position of the axle midpoint and heading since the last reset
    roll pitch         tilt; roll + = left side up, pitch + = nose down
    bax bay            accelerometer bias
    bgx bgy bgz        gyro bias
    north              direction of the magnetic field in the filter's frame
"""
import math
from collections import deque

import numpy as np

import roborana as rr
from roborana import G

NAMES = ("v w wr wl torque kr kl bearing tyre x y yaw roll pitch bax bay bgx bgy bgz north").split()
I = {k: i for i, k in enumerate(NAMES)}
NX, ND = len(NAMES), 9                  # the first 9 states are the ones the prediction models use
START = np.array([rr.STALL_TORQUE, rr.NO_LOAD_SPEED, rr.NO_LOAD_SPEED, rr.BEARING_FRICTION, rr.TYRE_FRICTION])

# ---- Tuning. Standard deviations.
PRIOR = dict(v=1e-3, w=1e-3, wr=1e-2, wl=1e-2,
             torque=.3, kr=.2, kl=.2, bearing=.6, tyre=.25,      # relative, on the starting values above
             x=1e-4, y=1e-4, yaw=1e-4, roll=.03, pitch=.03, bax=.2, bay=.2, bgx=.02, bgy=.02, bgz=.02, north=1.)
WALK = dict(v=.02, w=2., wr=.1, wl=.1,                            # per sqrt(second): how far the model can be off. Large w: heading follows the gyro
            torque=.003, kr=.004, kl=.004, bearing=.003, tyre=.003,
            x=1e-4, y=1e-4, yaw=1e-3, roll=2e-3, pitch=2e-3, bax=1e-3, bay=1e-3, bgx=2e-4, bgy=2e-4, bgz=2e-4, north=2e-3)
SOFTEN = 2.                             # accelerometer readings further off than this many sigma count for less
ACCEL_NOISE = (.5, .5, 1.)              # m/s^2, mostly vibration
GYRO_NOISE = .03                        # rad/s
MAG_NOISE_STILL, MAG_NOISE_MOVING = math.radians(10), math.radians(30)   # large: magnetic errors persist
MAG_FIELD_TOLERANCE = .15               # ignore the compass if the field strength is this far off its usual value
MAG_EVERY = .1                          # s
COMMAND_DELAY = .025                    # s from command to motion. Worth measuring on the robot: errors here cost the most
STILL_AFTER = .3                        # s without a command before the robot is taken as stopped
STILL_GYRO = .06                        # rad/s: above this someone is moving it by hand

wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


class KalmanFilter:
    def __init__(self, model, sensor=None):
        self.model = model
        self.sensor = np.asarray(rr.Robot().sensor if sensor is None else sensor)
        self.q = np.array([WALK[k] for k in NAMES]) ** 2
        self.restart()

    def restart(self):
        """Forget everything, including the learned motor and friction values."""
        self.x = np.zeros(NX)
        self.P = np.diag([PRIOR[k] ** 2 for k in NAMES])
        self.t = None
        self.commands = deque([(-1e9, (0., 0.))], maxlen=200)
        self.idle = 0.
        self.still = False
        self.mag_t, self.mag_norm, self.mag_bad, self.mag_ok = -1e9, None, 0., False

    def reset_position(self):
        """Make the current place and heading the new zero. Learned values are kept."""
        north = wrap(self.x[I["north"]] - self.x[I["yaw"]])
        # north - yaw is what the compass measured, so its uncertainty carries over to north alone
        i, j = I["north"], I["yaw"]
        var = self.P[i, i] + self.P[j, j] - 2 * self.P[i, j]
        for k in ("x", "y", "yaw", "north"):
            self.x[I[k]] = 0
            self.P[I[k], :] = self.P[:, I[k]] = 0
            self.P[I[k], I[k]] = PRIOR[k] ** 2
        self.x[i], self.P[i, i] = north, max(var, 1e-6)

    # ---- main entry point
    def update(self, t, command, accel, gyro, mag=None):
        """t in s, command (right, left) in -1..1, accel m/s^2, gyro rad/s, mag in any unit; robot frame."""
        if self.t is None or not 0 < t - self.t < 1.:        # first sample, or the microcontroller restarted
            if self.t is not None:
                self.commands = deque([(-1e9, (0., 0.))], maxlen=200)
            self.t = t
            self.commands.append((t, tuple(command)))
            return
        if tuple(command) != self.commands[-1][1]:
            self.commands.append((t, tuple(command)))
        while t - self.t > .06:                              # lost samples: carry on with the model alone
            self.t += .02
            self._predict(.02, self._command(self.t), gyro, None)
        dt, self.t = t - self.t, t
        u = self._command(t)
        self._predict(dt, u, gyro, accel)

        self.idle = self.idle + dt if u == (0., 0.) else 0.
        self.still = self.idle > STILL_AFTER and np.abs(gyro - self.x[I["bgx"]:I["bgz"] + 1]).max() < STILL_GYRO
        if self.still:
            for k in ("v", "w", "wr", "wl"):
                self._linear({k: 1.}, 0., 1e-3)
            self._linear({"bgx": 1.}, gyro[0], GYRO_NOISE)
            self._linear({"bgy": 1.}, gyro[1], GYRO_NOISE)
        if mag is not None and t - self.mag_t >= MAG_EVERY:
            self._compass(np.asarray(mag, float), t - self.mag_t)
            self.mag_t = t

    def _command(self, t):
        for when, c in reversed(self.commands):
            if when <= t - COMMAND_DELAY + 1e-6:
                return c
        return (0., 0.)

    # ---- one step: move the sigma points with the model, then compare with the accelerometer and gyro
    def _predict(self, dt, u, gyro, accel):
        x = self.x
        D = math.sqrt(NX) * self._root(self.P)                    # 2 NX equally weighted points (cubature rule)
        S = np.concatenate([x[:, None] + D, x[:, None] - D], axis=1)
        dyn = S[:ND].copy()
        dyn[4:] = START[:, None] * np.exp(np.clip(S[4:ND], -1.6, 1.6))
        out = self.model.step(dyn, u, dt)
        N = S.copy()
        N[:4] = out[:4]
        c, s = np.cos(S[I["yaw"]]), np.sin(S[I["yaw"]])
        N[I["x"]] += c * out[4] - s * out[5]
        N[I["y"]] += s * out[4] + c * out[5]
        N[I["yaw"]] += out[6]
        w = (S[1] + N[1]) / 2
        roll, pitch = S[I["roll"]], S[I["pitch"]]
        N[I["roll"]] += (gyro[0] - S[I["bgx"]] + pitch * w) * dt
        N[I["pitch"]] += (gyro[1] - S[I["bgy"]] - roll * w) * dt

        q, W = self.q * dt, 1 / (2 * NX)
        self.x = N.mean(axis=1)
        dN = N - self.x[:, None]
        P = W * dN @ dN.T
        P[np.diag_indices(NX)] += q
        self.P = P
        if accel is None:
            self._tidy()
            return

        # What the accelerometer and gyro should read at the shield, which is off the axle midpoint
        rx, ry, _ = self.sensor
        a, alpha = (N[0] - S[0]) / dt, (N[1] - S[1]) / dt
        roll, pitch, v, w = N[I["roll"]], N[I["pitch"]], N[0], N[1]
        Z = np.stack([a - alpha * ry - w * w * rx - G * np.sin(pitch) + N[I["bax"]],
                      v * w + alpha * rx - w * w * ry + G * np.sin(roll) * np.cos(pitch) + N[I["bay"]],
                      G * np.cos(roll) * np.cos(pitch),
                      w + N[I["bgz"]]])
        zm = Z.mean(axis=1)
        dZ = Z - zm[:, None]
        innov = np.array([*accel, gyro[2]]) - zm
        # The model's own error in speed and turn rate shows up in these readings too
        E = np.zeros((4, NX))
        E[0, 0], E[0, 1], E[1, 1], E[3, 1] = 1 / dt, -ry / dt, rx / dt, 1.
        Szz = W * dZ @ dZ.T + (E * q) @ E.T
        r = np.array([*ACCEL_NOISE, GYRO_NOISE]) ** 2
        soft = np.maximum(1, innov ** 2 / (np.diag(Szz) + r) / SOFTEN ** 2)  # knocks and bumps
        soft[3] = 1                                          # always believe the gyro, even when turned by hand
        r = r * soft
        Szz[np.diag_indices(4)] += r
        C = W * dN @ dZ.T + (E * q).T
        K = np.linalg.solve(Szz, C.T).T
        self.x = self.x + K @ innov
        self.P = self.P - K @ Szz @ K.T
        self._tidy()

    def _compass(self, mag, dt):
        r, p = self.x[I["roll"]], self.x[I["pitch"]]
        bx = mag[0] * math.cos(p) + math.sin(p) * (mag[1] * math.sin(r) + mag[2] * math.cos(r))
        by = mag[1] * math.cos(r) - mag[2] * math.sin(r)
        norm = float(np.linalg.norm(mag))
        self.mag_ok = False
        if norm < 1e-6 or math.hypot(bx, by) < .1 * norm:
            return
        seen = math.atan2(by, bx)                            # = north - yaw
        if self.mag_norm is None:
            if not self.still:                               # take the reference with the motors off
                return
            self._point_north(seen, norm)
        off = wrap(seen - (self.x[I["north"]] - self.x[I["yaw"]]))
        if abs(norm / self.mag_norm - 1) > MAG_FIELD_TOLERANCE or abs(off) > math.radians(45):
            self.mag_bad += min(dt, 1.)
            if self.mag_bad > 10 and self.still:             # the surroundings changed: start again from here
                self._point_north(seen, norm)
            return
        self.mag_bad, self.mag_ok = 0., True
        self.mag_norm += .002 * (norm - self.mag_norm)
        i, j = I["north"], I["yaw"]
        self._linear({"north": 1., "yaw": -1.}, self.x[i] - self.x[j] + off,
                     MAG_NOISE_STILL if self.still else MAG_NOISE_MOVING)

    def _point_north(self, seen, norm):
        i, j = I["north"], I["yaw"]
        self.x[i] = wrap(seen + self.x[j])
        self.P[i, :] = self.P[:, i] = 0
        self.P[i, i] = math.radians(5) ** 2
        self.mag_norm, self.mag_bad = norm, 0.

    def _linear(self, h, z, sd):
        idx, c = [I[k] for k in h], np.array(list(h.values()))
        PH = self.P[:, idx] @ c
        S = c @ PH[idx] + sd * sd
        self.x = self.x + PH / S * (z - c @ self.x[idx])
        self.P = self.P - np.outer(PH, PH) / S

    def _tidy(self):
        self.P = (self.P + self.P.T) / 2

    def _root(self, P):
        P = P + np.eye(NX) * 1e-13
        try:
            return np.linalg.cholesky(P)
        except np.linalg.LinAlgError:                        # rounding made it slightly indefinite
            w, V = np.linalg.eigh(P)
            self.P = (V * np.maximum(w, 1e-12)) @ V.T
            return np.linalg.cholesky(self.P + np.eye(NX) * 1e-12)

    # ---- results
    def values(self):
        """Learned motor and friction values in physical units."""
        return dict(zip(("torque", "kr", "kl", "bearing", "tyre"), START * np.exp(self.x[4:ND])))

    def state(self):
        x, sd = self.x, np.sqrt(np.maximum(np.diag(self.P), 0))
        return {"x": x[I["x"]], "y": x[I["y"]], "yaw": x[I["yaw"]], "speed": x[0], "turn": x[1],
                "wheels": [x[I["wl"]], x[I["wr"]]], "still": bool(self.still), "compass": self.mag_ok,
                "sd": {"speed": sd[0], "position": math.hypot(sd[I["x"]], sd[I["y"]]), "yaw": sd[I["yaw"]]}}
