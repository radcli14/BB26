"""Runs the Kalman filter on its own thread, so a slow prediction model never holds up the IMU stream."""
import math
import threading
import time
from collections import deque

import numpy as np

from kalman import KalmanFilter
from models import load_models

SEND_EVERY = 0.04           # s between position messages to the page
LOG_EVERY = 10.             # s between lines of learned values in the App Lab console
MERGE_ABOVE = 5             # samples waiting before the thread starts averaging them to catch up
MERGE_SPAN = 0.05           # s, the longest stretch averaged into one update


class Tracker(threading.Thread):
    def __init__(self, send):
        super().__init__(daemon=True)
        self.send = send
        self.samples, self.requests = deque(maxlen=200), deque()
        self.ready = threading.Event()
        self.heading = None     # robot heading from the chip's fusion, only used to line up the 3D view
        self.frame, self.epoch = None, 0

    # ---- called from the Bridge and web threads
    def sample(self, ms, left, right, accel, gyro, mag):
        """Raw readings on the shield's axes: m/s^2, deg/s, uT. The shield's Y points forward and its X to the right."""
        turn = lambda v: np.array([v[1], -v[0], v[2]], float)
        self.samples.append((ms / 1000, (right / 100, left / 100), turn(accel), np.radians(turn(gyro)), turn(mag)))
        self.ready.set()

    def orientation(self, w, x, y, z):
        n = w * w + x * x + y * y + z * z
        if n:                   # direction of the shield's Y axis on the ground
            self.heading = math.atan2(1 - 2 * (x * x + z * z) / n, 2 * (x * y - w * z) / n)

    def request(self, what, value=None):
        self.requests.append((what, value))
        self.ready.set()

    # ---- the thread
    def run(self):
        self.models, self.why = load_models()
        print(f"[filter] models: {', '.join(self.models)}" + (f" (no MuJoCo: {self.why})" if self.why else ""), flush=True)
        self.filter = KalmanFilter(self.models["equations"])
        self.samples.clear()
        sent = logged = 0.
        ms = None
        while True:
            self.ready.wait()
            self.ready.clear()
            while self.requests:
                self._do(*self.requests.popleft())
            while self.samples:
                s = self._next()
                t0 = time.perf_counter()
                try:
                    self.filter.update(*s)
                    ok = np.isfinite(self.filter.x).all() and np.isfinite(self.filter.P).all()
                except (np.linalg.LinAlgError, FloatingPointError):
                    ok = False
                if not ok:
                    print("[filter] numerical trouble, starting again", flush=True)
                    self.filter.restart()
                    self._new_origin()
                now = time.perf_counter()
                ms = (now - t0) * 1e3 if ms is None else ms + .02 * ((now - t0) * 1e3 - ms)
                if now - sent > SEND_EVERY:
                    sent = now
                    self.send(self.message(ms))
                if now - logged > LOG_EVERY:
                    logged = now
                    v = self.filter.values()
                    print(f"[filter] {self.filter.model.label}: stall torque {v['torque']:.3f} N m, no-load speed "
                          f"R {v['kr'] * 60 / 2 / math.pi:.0f} L {v['kl'] * 60 / 2 / math.pi:.0f} RPM, bearing {v['bearing'] * 1e3:.1f} mN m, "
                          f"tyre {v['tyre']:.2f}, {ms:.1f} ms per update", flush=True)
                if self.requests:
                    break

    def _next(self):
        first = self.samples.popleft()
        if len(self.samples) < MERGE_ABOVE:
            return first
        group = [first]
        while self.samples and self.samples[0][1] == first[1] and 0 < self.samples[0][0] - first[0] < MERGE_SPAN:
            group.append(self.samples.popleft())
        return (group[-1][0], first[1], *(np.mean([g[i] for g in group], axis=0) for i in (2, 3, 4)))

    def _do(self, what, value):
        if what == "reset":
            self.filter.reset_position()
            self._new_origin()
        elif what == "model" and self.models.get(value):
            self.filter.model = self.models[value]
            print(f"[filter] predicting with {self.filter.model.label}", flush=True)

    def _new_origin(self):
        self.frame, self.epoch = self.heading, self.epoch + 1

    def _frame(self):
        if self.frame is None and self.heading is not None:     # first heading from the chip
            self.frame = self.heading - float(self.filter.state()["yaw"])
        return self.frame or 0.

    def message(self, ms):
        s = self.filter.state()
        return {"x": float(s["x"]), "y": float(s["y"]), "yaw": float(s["yaw"]), "speed": float(s["speed"]),
                "wheels": [float(w) for w in s["wheels"]], "frame": self._frame(), "epoch": self.epoch,
                "model": self.filter.model.name, "models": list(self.models), "why": self.why, "ms": round(ms, 2)}
