import threading
import time

from arduino.app_utils import App, Bridge
from arduino.app_bricks.web_ui import WebUI

from health import Health, describe

print("Python app started, waiting for MCU...", flush=True)

ui = WebUI()  # serves ../assets/index.html (port 7000 by default)

# Where the Kalman filter for position and speed runs, chosen on the dashboard:
#   off       nowhere, and the sketch only sends readings at the dashboard's 25 Hz
#   board     here (tracker.py), on every 100 Hz reading
#   browser   in the web page (assets/filter), on every 100 Hz reading; this app only passes them on
MODES = ("off", "board", "browser")
mode = "off"
tracker = None                  # loaded the first time "board" is chosen, so "off" costs nothing
loading = threading.Lock()
forward = []                    # readings waiting to go to the browser
last_ms, last_asked = None, 0.

HEALTH_EVERY, PRINT_EVERY = 2, 5      # s between load reports to the page, and how many of those per line printed here
health = Health()
readings = mcu_restarts = 0


def on_status(msg):
    print(f"[MCU] {msg}", flush=True)


# The sketch sends whole numbers in the BNO055's own units, to fit the 115200 baud link
ACCEL, GYRO, ANGLE, MAG = 1 / 100, 1 / 16, 1 / 16, 1 / 16      # m/s^2, deg/s, deg, uT
raw = {"accel": [0, 0, 0], "gyro": [0, 0, 0]}


def set_mode(value):
    global mode
    if value not in MODES or value == mode:
        return
    forward.clear()
    mode = value
    print(f"[filter] {mode}", flush=True)
    if mode == "board":
        threading.Thread(target=start_board_filter, daemon=True).start()     # loading numpy takes a moment


def start_board_filter():
    global tracker, mode
    with loading:
        if tracker is not None:
            tracker.request("restart")
            return
        try:
            from tracker import Tracker
            t = Tracker(lambda state: mode == "board" and ui.send_message("track", state))
            t.start()
            tracker = t
        except Exception as e:
            print(f"[filter] could not start: {type(e).__name__}: {e}", flush=True)
            mode = "off"


def ask_for_rate(ms):
    """Tell the sketch to send every reading (100 Hz) or only the dashboard's (25 Hz), if it isn't already.
    Checked against what arrives, so it also recovers when either side restarts."""
    global last_ms, last_asked, readings, mcu_restarts
    gap, last_ms = None if last_ms is None else ms - last_ms, ms
    readings += 1
    if gap is not None and gap < 0:         # its clock went back to zero
        mcu_restarts += 1
        print("[health] The MCU restarted while the Linux side kept running", flush=True)
    want = mode != "off"
    if gap is not None and gap > 0 and (gap < 25) != want and time.monotonic() - last_asked > .5:
        last_asked = time.monotonic()
        Bridge.notify("every_reading", want)


def on_imu_raw(ms, left, right, ax, ay, az, gx, gy, gz, mx, my, mz):
    """100 Hz with the filter on, 25 Hz with it off: time stamp, the drive command being applied, and
    unfused accelerometer, gyro and magnetometer."""
    if last_ms is None:
        print(f"Receiving readings from the MCU. Kalman filter: {mode}", flush=True)
    raw["accel"] = [ax * ACCEL, ay * ACCEL, az * ACCEL]
    raw["gyro"] = [gx * GYRO, gy * GYRO, gz * GYRO]
    ask_for_rate(ms)
    if mode == "board" and tracker:
        tracker.sample(ms, left, right, raw["accel"], raw["gyro"], [mx * MAG, my * MAG, mz * MAG])
    elif mode == "browser":
        forward.append([ms, left, right, ax, ay, az, gx, gy, gz, mx, my, mz])


def on_imu_data(lx, ly, lz, heading, roll, pitch, c_sys, c_gyro, c_acc, c_mag, qw, qx, qy, qz):
    """25 Hz: the BNO055's fused outputs, passed on to the dashboard with the latest raw readings."""
    if mode == "board" and tracker:
        tracker.orientation(qw, qx, qy, qz)
    message = {
        "accel":   raw["accel"],
        "linear":  [lx * ACCEL, ly * ACCEL, lz * ACCEL],
        "heading": heading * ANGLE,
        "roll":    roll * ANGLE,
        "pitch":   pitch * ANGLE,
        "calib":   [c_sys, c_gyro, c_acc, c_mag],
        "quat":    [qw, qx, qy, qz],
        "gyro":    raw["gyro"],
        "filter":  mode,
    }
    if mode == "browser":       # the sketch's own whole numbers; assets/filter/tracker.js scales them
        message["raw"] = forward[:]
        forward.clear()
    ui.send_message("imu", message)


def on_filter(sid, data):
    """Web UI sends {"mode": "off" | "board" | "browser"}, {"reset": true} or {"model": "equations" | "mujoco"}.
    The last two are for the board's filter."""
    if data.get("mode"):
        set_mode(str(data["mode"]))
    if tracker and data.get("reset"):
        tracker.request("reset")
    if tracker and data.get("model"):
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
ui.on_message("filter", on_filter)
Bridge.provide("status_msg", on_status)
Bridge.provide("imu_data", on_imu_data)
Bridge.provide("imu_raw", on_imu_raw)


def watch():
    """Send the board's load to the page every HEALTH_EVERY seconds, for the browser console. That log survives
    if the board resets. Also prints it here, less often."""
    global readings
    count, warned = 0, False
    while True:
        time.sleep(HEALTH_EVERY)
        count += 1
        h = health.read()
        h.update(readings=round(readings / HEALTH_EVERY), mcuRestarts=mcu_restarts, filter=mode)
        readings = 0
        ui.send_message("health", h)
        if count % PRINT_EVERY == 0:
            print(f"[health] {describe(h)}, {h['readings']} readings/s, filter {mode}", flush=True)
        if last_ms is None and not warned and count * HEALTH_EVERY >= 15:
            warned = True
            print("No readings from the MCU after 15 s. Is the sketch from this version uploaded, and the shield seated?", flush=True)


up = health.uptime()
if up is not None:
    print(f"The board has been running for {up:.0f} s" + (" (it started less than 3 minutes ago)" if up < 180 else ""), flush=True)
threading.Thread(target=watch, daemon=True).start()
App.run()
