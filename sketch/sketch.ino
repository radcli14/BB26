/****************************************************************************
* sketch.ino
* Streams BNO055 readings to the Linux side over Bridge: raw at 100 Hz for the
* Kalman filter, fused at 50 Hz for the dashboard. Drives the two servos.
****************************************************************************/

#include <Arduino_RouterBridge.h>
#include <Arduino_NineAxesMotion.h>
#include <Wire.h>
#include <Servo.h>

NineAxesMotion mySensor;
unsigned long lastStreamTime = 0;
const unsigned long RAW_PERIOD_MS = 10;   // 100 Hz, the BNO055's fastest rate in NDOF mode
bool sendFused = false;                   // every second pass, so 50 Hz

// --- Drive servos (continuous rotation, BOE-Bot style)
// Wired so that D5 drives the bot's LEFT wheel and D6 its RIGHT wheel (left/right seen from behind).
const int LEFT_SERVO_PIN  = 5;   // shield OUT5
const int RIGHT_SERVO_PIN = 6;   // shield OUT6
Servo leftServo, rightServo;

// Per-wheel center pulse (us). Speed 0 no longer uses these (it cuts the pulses),
// but nudging them makes low speeds symmetric forward vs. backward.
const int LEFT_STOP_US  = 1500;
const int RIGHT_STOP_US = 1500;
const int SPEED_RANGE_US = 200;  // +/-200 us from stop = full speed

// Set one wheel. Speed 0 = "true stop": stop sending pulses entirely (detach),
// so an imperfectly trimmed servo has no signal to creep on.
void setWheel(Servo &servo, int pin, int stopUs, int dir, int speed)
{
  if (speed == 0)
  {
    if (servo.attached()) servo.detach();   // pin goes idle (no pulses) -> motor off
    return;
  }
  if (!servo.attached()) servo.attach(pin);
  servo.writeMicroseconds(stopUs + dir * speed * SPEED_RANGE_US / 100);
}

// Speeds in -100..100, positive = forward for that wheel (verified on the bench).
// The servos are mounted mirror-image, so the two wheels get opposite pulse offsets.
void drive(int left, int right)
{
  left  = constrain(left,  -100, 100);
  right = constrain(right, -100, 100);
  setWheel(leftServo,  LEFT_SERVO_PIN,  LEFT_STOP_US,  +1, left);
  setWheel(rightServo, RIGHT_SERVO_PIN, RIGHT_STOP_US, -1, right);
}

// --- Remote drive commands from the Linux side (web UI -> Python -> Bridge)
// Safety: if no command arrives for DRIVE_TIMEOUT_MS, the wheels stop.
// The web page re-sends the command while a button is held.
const unsigned long DRIVE_TIMEOUT_MS = 500;
volatile int cmdLeft = 0, cmdRight = 0;
volatile unsigned long lastCmdTime = 0;
int appliedLeft = 0, appliedRight = 0;

void onDrive(int left, int right)
{
  cmdLeft = left;
  cmdRight = right;
  lastCmdTime = millis();
}

// The link to the Linux side runs at 115200 baud, which 100 Hz of floats would nearly fill. Send whole
// numbers in the BNO055's own units instead: 1/100 m/s^2, 1/16 deg/s, 1/16 deg, 1/16 uT. main.py scales them back.
int whole(float value, int perUnit)
{
  return (int)lroundf(value * perUnit);
}

void setup()
{
  Wire.begin();
  mySensor.initSensor();
  mySensor.setOperationMode(OPERATION_MODE_NDOF);
  mySensor.setUpdateMode(MANUAL);   // MANUAL: every read needs its matching update*() first
  pinMode(LEFT_SERVO_PIN, OUTPUT);  digitalWrite(LEFT_SERVO_PIN, LOW);    // no pulses until commanded
  pinMode(RIGHT_SERVO_PIN, OUTPUT); digitalWrite(RIGHT_SERVO_PIN, LOW);

  Bridge.begin();
  Bridge.provide("drive", onDrive);
}

void loop()
{
  // Apply the latest drive command in the main loop; stop if commands go stale
  int l = cmdLeft, r = cmdRight;
  if (millis() - lastCmdTime > DRIVE_TIMEOUT_MS) { l = 0; r = 0; }
  if (l != appliedLeft || r != appliedRight)
  {
    drive(l, r);
    appliedLeft = l;
    appliedRight = r;
  }

  unsigned long now = millis();
  if (now - lastStreamTime >= RAW_PERIOD_MS)
  {
    // Keep to a fixed 10 ms grid, unless we have fallen behind
    lastStreamTime = (now - lastStreamTime < 2 * RAW_PERIOD_MS) ? lastStreamTime + RAW_PERIOD_MS : now;

    mySensor.updateAccel();         // needed in MANUAL mode for readAccelerometer()
    mySensor.updateGyro();          // needed in MANUAL mode for readGyro()
    mySensor.updateMag();           // needed in MANUAL mode for readMagnetometer()

    // Unfused readings with their time (ms) and the drive command in force
    Bridge.notify(
      "imu_raw",
      now, appliedLeft, appliedRight,
      whole(mySensor.readAccelerometer(X_AXIS), 100), whole(mySensor.readAccelerometer(Y_AXIS), 100), whole(mySensor.readAccelerometer(Z_AXIS), 100),
      whole(mySensor.readGyro(X_AXIS), 16), whole(mySensor.readGyro(Y_AXIS), 16), whole(mySensor.readGyro(Z_AXIS), 16),
      whole(mySensor.readMagnetometer(X_AXIS), 16), whole(mySensor.readMagnetometer(Y_AXIS), 16), whole(mySensor.readMagnetometer(Z_AXIS), 16)
    );

    sendFused = !sendFused;
    if (!sendFused) return;

    mySensor.updateEuler();
    mySensor.updateQuat();          // needed in MANUAL mode for readQuat*()
    mySensor.updateLinearAccel();   // needed in MANUAL mode for readLinearAcceleration()
    mySensor.updateCalibStatus();

    // Fused by the BNO055, for the dashboard
    Bridge.notify(
      "imu_data",
      whole(mySensor.readLinearAcceleration(X_AXIS), 100),
      whole(mySensor.readLinearAcceleration(Y_AXIS), 100),
      whole(mySensor.readLinearAcceleration(Z_AXIS), 100),
      whole(mySensor.readEulerHeading(), 16),
      whole(mySensor.readEulerRoll(), 16),
      whole(mySensor.readEulerPitch(), 16),
      (int)mySensor.readSystemCalibStatus(),
      (int)mySensor.readGyroCalibStatus(),
      (int)mySensor.readAccelCalibStatus(),
      (int)mySensor.readMagCalibStatus(),
      // Raw quaternion (int16, 1 unit = 1/16384); normalized on the web page
      (int)mySensor.readQuatW(),
      (int)mySensor.readQuatX(),
      (int)mySensor.readQuatY(),
      (int)mySensor.readQuatZ()
    );
  }
}
