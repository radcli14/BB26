from arduino.app_utils import App, Bridge
from arduino.app_bricks.web_ui import WebUI

from tracker import Tracker

print("Python app started, waiting for MCU...", flush=True)

ui = WebUI()  # serves ../assets/index.html (port 7000 by default)
tracker = Tracker(lambda state: ui.send_message("track", state))   # position and speed from the Kalman filter


def on_status(msg):
    print(f"[MCU] {msg}", flush=True)


# The sketch sends whole numbers in the BNO055's own units, to fit the 115200 baud link
ACCEL, GYRO, ANGLE, MAG = 1 / 100, 1 / 16, 1 / 16, 1 / 16      # m/s^2, deg/s, deg, uT
raw = {"accel": [0, 0, 0], "gyro": [0, 0, 0]}


def on_imu_raw(ms, left, right, ax, ay, az, gx, gy, gz, mx, my, mz):
    """100 Hz: time stamp, the drive command being applied, and unfused accelerometer, gyro and magnetometer."""
    raw["accel"] = [ax * ACCEL, ay * ACCEL, az * ACCEL]
    raw["gyro"] = [gx * GYRO, gy * GYRO, gz * GYRO]
    tracker.sample(ms, left, right, raw["accel"], raw["gyro"], [mx * MAG, my * MAG, mz * MAG])


def on_imu_data(lx, ly, lz, heading, roll, pitch, c_sys, c_gyro, c_acc, c_mag, qw, qx, qy, qz):
    """25 Hz: the BNO055's fused outputs, passed on to the dashboard with the latest raw readings."""
    tracker.orientation(qw, qx, qy, qz)
    ui.send_message("imu", {
        "accel":   raw["accel"],
        "linear":  [lx * ACCEL, ly * ACCEL, lz * ACCEL],
        "heading": heading * ANGLE,
        "roll":    roll * ANGLE,
        "pitch":   pitch * ANGLE,
        "calib":   [c_sys, c_gyro, c_acc, c_mag],
        "quat":    [qw, qx, qy, qz],
        "gyro":    raw["gyro"],
    })


def on_track(sid, data):
    """Web UI sends {"reset": true} or {"model": "equations" | "mujoco"}."""
    if data.get("reset"):
        tracker.request("reset")
    if data.get("model"):
        tracker.request("model", str(data["model"]))


def on_drive(sid, data):
    """Web UI sends {"left": -100..100, "right": -100..100}; forward it to the MCU."""
    try:
        left = max(-100, min(100, int(data.get("left", 0))))
        right = max(-100, min(100, int(data.get("right", 0))))
        Bridge.notify("drive", left, right)
    except Exception as e:
        print(f"[drive] {e}", flush=True)


ui.on_message("drive", on_drive)
ui.on_message("track", on_track)
Bridge.provide("status_msg", on_status)
Bridge.provide("imu_data", on_imu_data)
Bridge.provide("imu_raw", on_imu_raw)
tracker.start()
App.run()
