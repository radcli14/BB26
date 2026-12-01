# BB26

Frankenstein Boe Bot with Arduino, updated for the year 2026.

BB26 is a Parallax BOE-Bot chassis and servos brought back to life on an **Arduino UNO Q** with the **Arduino 9 Axes Motion Shield (Bosch BNO055)**. It runs as an **Arduino App Lab** app. The STM32 microcontroller reads the IMU and drives the wheels. The Linux side serves a live web dashboard with acceleration plots, angular-velocity plots, a **three.js 3D orientation viewer** driven by the BNO055 quaternion, and hold-to-drive controls.

## Features

- **Live IMU dashboard:** acceleration, linear acceleration (gravity removed) and angular velocity, streamed at 50 Hz
- **3D orientation:** your own GLB model rotated by the sensor-fusion quaternion, in a Z-up ENU frame
- **Web drive controls:** forward, backward, spin left and spin right buttons, a speed slider, arrow keys / WASD, and Space to stop
- **Fail-safe stop:** the wheels stop if drive commands stop arriving for 500 ms, and a stopped wheel gets no servo pulses at all, so there is no creep from imperfect trim

## Hardware

| Part | Notes |
|---|---|
| Arduino UNO Q | MCU runs the sketch; Linux runs Python and the web UI |
| Arduino 9 Axes Motion Shield | BNO055 over I2C, in NDOF fusion mode |
| 2× Parallax continuous-rotation servos | Left on **D6** (shield OUT6), right on **D5** (shield OUT5) |
| 5–6 V servo supply (recommended) | Tie its ground to the board's ground |

> **Check the servo plug against the shield's 3-pin connectors before powering up.** The shield's TinkerKit connectors carry the signal on the middle pin, but a servo plug has power (red) in the middle. Use jumper wires if they don't match.

## Repository layout

This repository *is* the App Lab app folder:

```
BB26/
├── app.yaml              App Lab manifest (WebUI brick)
├── python/main.py        Bridge ⇄ WebUI relay: IMU data out, drive commands in
├── sketch/sketch.ino     MCU: BNO055 readout, servo drive, command timeout
└── assets/
    ├── index.html        Dashboard, three.js viewer, drive controls
    └── ArduinoMotion.glb 3D model shown in the viewer (Z-up)
```

## Install on the UNO Q

From a shell on the board (SSH or `adb shell`):

```bash
cd ~/ArduinoApps
git clone https://github.com/radcli14/BB26.git bb26
```

Then reopen Arduino App Lab. **BB26** should appear in your apps.

The sketch needs these libraries, which you can add from the app's library panel in App Lab:

- **Servo** 1.3.0 or newer (older versions don't support the UNO Q)
- **Arduino_NineAxesMotion**
- **Arduino_RouterBridge** (added automatically)

## Use

1. Run the app from App Lab.
2. Open `http://<board-ip>:7000`, or `localhost:7000` when using the UNO Q as a computer.
3. Hold a direction button, or the arrow keys / WASD, to drive. Release, or press Space, to stop.

The 3D viewer loads three.js from a CDN, so the device viewing the page needs internet access.

## Tuning

| Where | Setting | Purpose |
|---|---|---|
| `sketch.ino` | `LEFT_STOP_US`, `RIGHT_STOP_US` | Balance low-speed forward vs. backward |
| `sketch.ino` | `SPEED_RANGE_US` | Pulse offset at full speed (default ±200 µs) |
| `sketch.ino` | `DRIVE_TIMEOUT_MS` | Fail-safe stop delay (default 500 ms) |
| `index.html` | `MOVES` | Wheel directions for each button |
| `index.html` | `CONJUGATE`, `WORLD_YAW_DEG` | Quaternion convention and the viewer's reference heading |

## License

MIT. See [LICENSE](LICENSE).

---

Made by [DC Engineer](https://dc-engineer.com).
