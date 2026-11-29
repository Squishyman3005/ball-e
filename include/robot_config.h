// Tunables for the robot firmware (src/robot: envs `robot` and `robot_clasp`). Units and sign conventions:
// lib/balance/src/frame.h (robot frame: +x right, +y forward, seen from above). Motor/encoder pins and wheel sizes
// are in motor_config.h, IMU pins in imu_pins.h.
//
// Values marked TUNE are first guesses; the bring-up order is in the comment at the top of src/robot/main.cpp.
#pragma once
#include "arming.h"
#include "control.h"
#include "drive.h"
#include "frame.h"
#include "motor_config.h"

// ---- IMU mounting -------------------------------------------------------------------------------------------
// TUNE: identity = IMU flat, chip side up, printed +Y arrow toward Motor 1 (the front), +X to the right.
// Check with imu_monitor: leaning forward must give fwd > 0, leaning right must give right > 0.
inline balance::Mount imuMount() { return {}; }
constexpr float TILT_TAU_SEC = 0.5f;  // complementary filter time constant

// ---- wheel geometry ----------------------------------------------------------------------------------------
// Where each wheel sits around the body, degrees clockwise from the front seen from above (motor_config.h order).
constexpr float WHEEL_AZIMUTH_DEG[MOTOR_COUNT] = {0, 120, 240};
// TUNE: which tangent +command pushes along. Find it with the direction-test keys (f/b/l/r) on the ball: if the
// ball goes the opposite way to the key, flip this. If only ONE wheel is wrong, fix that motor's motorReverse in
// motor_config.h instead (motors_all: all three at +cmd must spin the robot the same way round).
constexpr bool WHEEL_DRIVE_FLIP = false;

inline void wheelGeometry(balance::WheelGeom g[MOTOR_COUNT]) {
  static_assert(MOTOR_COUNT == balance::WHEEL_COUNT, "drive mixing assumes three wheels");
  float d[MOTOR_COUNT], s[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) d[i] = MOTORS[i].wheelDiameterMm;
  balance::wheelSizeScales(d, s);  // the 82 mm front wheel gets 48/82 = 0.59 so surface speeds match
  for (int i = 0; i < MOTOR_COUNT; i++) {
    g[i].driveAngleDeg = balance::tangentialDriveAngle(WHEEL_AZIMUTH_DEG[i], WHEEL_DRIVE_FLIP);
    g[i].sizeScale = s[i];
  }
}

// ---- balance -----------------------------------------------------------------------------------------------
inline balance::BalanceGains balanceGains() {
  balance::BalanceGains g;
  g.kp = 1.0f / 15.0f;  // TUNE: full output at 15 deg of lean. Raise until it holds itself up, then add kd.
  g.kd = 0.0f;          // TUNE: per deg/s. Damps the wobble that a higher kp brings; start ~kp/20.
  g.deadbandDeg = 1.0f;
  return g;
}

// TUNE: spin damping. Yaw command = -KYAW * yaw rate (deg/s), the same on all wheels. 0 = off. If the robot
// slowly spins on the ball, try ~0.002; if it spins FASTER with it on, flip the sign.
constexpr float KYAW = 0.0f;

inline balance::Budget budget() {
  balance::Budget b;
  b.mode = balance::Budget::Priority;  // balance takes what it needs, the joystick gets the rest ('m' toggles)
  b.balanceMax = 0.7f;                 // Fixed mode only
  b.userMax = 0.3f;                    // TUNE: full stick = 30% output
  return b;
}

// Command ramp for the robot: fast enough to balance (0 -> 100% in 50 ms), still softens steps on the gearbox.
constexpr float ROBOT_SLEW_PER_SEC = 20.0f;

// ---- safety and arming -------------------------------------------------------------------------------------
inline balance::SupervisorConfig supervisorConfig() {
  balance::SupervisorConfig c;
  c.joystickTimeoutMs = 200;  // no packet for this long -> joystick input ignored (balancing continues)
  c.imuTimeoutMs = 20;        // no good IMU sample for this long -> motors off
  c.maxTiltDeg = 30;          // fallen over -> motors off, latched...
  c.rearmTiltDeg = 5;         // ...until stood back within this
  return c;
}
constexpr float ARM_MAX_TILT_DEG = 5;  // must be this close to upright to start balancing

// Direction tests (serial f/b/l/r/y, disarmed only): push this hard, for this long.
constexpr float    DIRTEST_CMD = 0.25f;
constexpr uint32_t DIRTEST_MS  = 500;

// ---- leg servos (robot_clasp build only) -------------------------------------------------------------------
// One Power HD 1501MG position servo per leg (leg i carries motor i). Signal pins are unused by motors and IMU.
// Power them from the 5 V buck, NOT the S3: each can draw ~2.5 A when stalled against the ball. Buck GND must
// also go to S3 GND. They move one at a time (leg 1, 2, 3 down; 3, 2, 1 up) to limit the buck's peak current.
constexpr int LEG_SERVO_PINS[MOTOR_COUNT] = {16, 18, 21};
constexpr int LEG_SERVO_MIN_US = 800;   // 1501MG travel limits: no write ever goes outside these
constexpr int LEG_SERVO_MAX_US = 2200;
// TUNE with leg_servo_test: pulse for leg up (clear of the ball) and down (wheel pressed on the ball). Placeholders:
// 1500/1500 means the legs don't move until these are measured.
constexpr int LEG_UP_US[MOTOR_COUNT]   = {1500, 1500, 1500};
constexpr int LEG_DOWN_US[MOTOR_COUNT] = {1500, 1500, 1500};

inline balance::ArmingConfig armingConfig(bool clasp) {
  balance::ArmingConfig c;
  c.clasp = clasp;
  c.longPressMs = 1000;  // hold the stick button 1 s (disarmed) to raise the legs
  c.legSweepMs = 1000;   // one leg's full travel; three legs = 3 s
  c.settleMs = 300;      // after the last leg, before balancing
  return c;
}
