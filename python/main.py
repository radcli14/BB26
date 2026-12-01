from arduino.app_utils import App, Bridge
from arduino.app_bricks.web_ui import WebUI

print("Python app started, waiting for MCU...", flush=True)

ui = WebUI()  # serves ../assets/index.html (port 7000 by default)


def on_status(msg):
    print(f"[MCU] {msg}", flush=True)


def on_imu_data(ax, ay, az, lx, ly, lz, heading, roll, pitch,
                c_sys, c_gyro, c_acc, c_mag,
                qw, qx, qy, qz,
                gx, gy, gz):
    ui.send_message("imu", {
        "accel":   [ax, ay, az],
        "linear":  [lx, ly, lz],
        "heading": heading,
        "roll":    roll,
        "pitch":   pitch,
        "calib":   [c_sys, c_gyro, c_acc, c_mag],
        "quat":    [qw, qx, qy, qz],
        "gyro":    [gx, gy, gz],
    })


def on_drive(sid, data):
    """Web UI sends {"left": -100..100, "right": -100..100}; forward it to the MCU."""
    try:
        left = max(-100, min(100, int(data.get("left", 0))))
        right = max(-100, min(100, int(data.get("right", 0))))
        Bridge.notify("drive", left, right)
    except Exception as e:
        print(f"[drive] {e}", flush=True)


ui.on_message("drive", on_drive)
Bridge.provide("status_msg", on_status)
Bridge.provide("imu_data", on_imu_data)
App.run()
