"""Numbers the Kalman filter needs from the RoboRana URDF: mass, inertia, wheel and contact geometry.

Reading them from the URDF keeps the filter in step with the robot model in assets/roborana.
Robot frame: origin at the middle of the drive axle, X forward, Y left, Z up. SI units.
"""
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ASSETS = Path(__file__).resolve().parent.parent / "assets" / "roborana"
URDF = ASSETS / "urdf" / "roborana.urdf"
MESHES = ASSETS / "meshes"
G = 9.81

# Starting motor and friction values, and all the filter's tuning, shared with the browser's filter
SETTINGS = json.loads((ASSETS.parent / "filter" / "settings.json").read_text())
_m = SETTINGS["motor"]
SUPPLY = _m["supply"] / 6.0                         # the servo data sheet is for 6 V
STALL_TORQUE = _m["stall_torque"] * SUPPLY          # N m at the wheel
NO_LOAD_SPEED = _m["no_load_rpm"] * 2 * math.pi / 60 * SUPPLY      # rad/s at a 100% command
ROTOR_INERTIA, BEARING_FRICTION, TYRE_FRICTION = _m["rotor_inertia"], _m["bearing_friction"], _m["tyre_friction"]


def _vec(el, key, default="0 0 0"):
    return np.array([float(v) for v in (el.get(key, default) if el is not None else default).split()])


def _pose(el):
    T = np.eye(4)
    r, p, y = _vec(el, "rpy")
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    T[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    T[:3, 3] = _vec(el, "xyz")
    return T


class Robot:
    def __init__(self, path=URDF):
        root = ET.parse(path).getroot()
        links = {l.get("name"): l for l in root.findall("link")}
        T = {"chassis": np.eye(4)}
        joints = root.findall("joint")
        while len(T) < len(links):                  # walk out from the base link
            for j in joints:
                parent, child = j.find("parent").get("link"), j.find("child").get("link")
                if parent in T and child not in T:
                    T[child] = T[parent] @ _pose(j.find("origin"))
        parts = []
        for name, l in links.items():
            i = l.find("inertial")
            P = T[name] @ _pose(i.find("origin"))
            t = {k: float(v) for k, v in i.find("inertia").attrib.items()}
            I = np.array([[t["ixx"], t["ixy"], t["ixz"]], [t["ixy"], t["iyy"], t["iyz"]], [t["ixz"], t["iyz"], t["izz"]]])
            parts.append((float(i.find("mass").get("value")), P[:3, 3], P[:3, :3] @ I @ P[:3, :3].T))
        self.mass = sum(p[0] for p in parts)
        self.com = sum(p[0] * p[1] for p in parts) / self.mass
        # Yaw inertia about the axle midpoint, which is the point the robot spins around
        self.yaw_inertia = sum(I[2, 2] + m * (c[0] ** 2 + c[1] ** 2) for m, c, I in parts)

        def contact(name):
            c = links[name].find("collision")
            return (T[name] @ _pose(c.find("origin")))[:3, 3], c.find("geometry")[0]
        right, shape = contact("wheel_right")
        left, _ = contact("wheel_left")
        tail, _ = contact("wheel_rear")
        self.wheel_radius = float(shape.get("radius"))
        self.half_track = (left[1] - right[1]) / 2
        self.tail_x = -tail[0]                      # tail ball distance behind the axle
        self.tail_load = self.mass * G * -self.com[0] / self.tail_x
        self.wheel_inertia = float(links["wheel_right"].find("inertial/inertia").get("iyy")) + ROTOR_INERTIA
        self.sensor = T["motion_shield"][:3, 3]     # middle of the shield, close enough to the BNO055
