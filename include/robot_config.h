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
#include "leg_geometry.h"
#include "motor_config.h"

// ---- IMU mounting -------------------------------------------------------------------------------------------
// TUNE: identity = IMU flat, chip side up, printed +Y arrow toward Motor 1 (the front), +X to the right.
// Check with imu_monitor: leaning forward must give fwd > 0, leaning right must give right > 0.
inline balance::Mount imuMount() { return {}; }
constexpr float TILT_TAU_SEC = 0.5f;  // complementary filter time constant

// ---- wheel geometry ----------------------------------------------------------------------------------------
// Where each wheel sits around the body, degrees clockwise from the front seen from above (motor_config.h order).
constexpr float WHEEL_AZIMUTH_DEG[MOTOR_COUNT] = {0, 120, 240};
// How the wheels meet the ball. Ball-E's wheels push RADIALLY: straight in toward / out from the centre (drive.h).
// Set false only for a build whose wheels push along the tangent.
constexpr bool WHEELS_PUSH_RADIALLY = true;
// TUNE: radial: false = +command pushes the robot OUT along that wheel's position, true = IN. Find it with the
// direction-test keys (f/b/l/r) on the ball: if the ball goes the opposite way to the key, flip this. If only ONE
// wheel is wrong, fix that motor's motorReverse in motor_config.h instead (motors_all at +cmd: with radial wheels
// all three must push the same way, all out or all in, so the robot squeezes the ball rather than moving).
constexpr bool WHEEL_DRIVE_FLIP = false;

inline void wheelGeometry(balance::WheelGeom g[MOTOR_COUNT]) {
  static_assert(MOTOR_COUNT == balance::WHEEL_COUNT, "drive mixing assumes three wheels");
  float d[MOTOR_COUNT], s[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) d[i] = MOTORS[i].wheelDiameterMm;
  balance::wheelSizeScales(d, s);  // the 82 mm front wheel gets 48/82 = 0.59 so surface speeds match
  for (int i = 0; i < MOTOR_COUNT; i++) {
    g[i].driveAngleDeg = WHEELS_PUSH_RADIALLY ? balance::radialDriveAngle(WHEEL_AZIMUTH_DEG[i], WHEEL_DRIVE_FLIP)
                                              : balance::tangentialDriveAngle(WHEEL_AZIMUTH_DEG[i], WHEEL_DRIVE_FLIP);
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

// TUNE (tangential wheels only): spin damping. Yaw command = -KYAW * yaw rate (deg/s), the same on all wheels.
// 0 = off. Radial wheels can't spin the robot, so it's ignored when WHEELS_PUSH_RADIALLY.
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
// Where the legs go: computed from the ball size and leg geometry below (LEG_TARGETS_FROM_GEOMETRY = true), or
// the hand-measured LEG_UP_US / LEG_DOWN_US. If the geometry isn't filled in or doesn't solve, the firmware says
// why at boot and falls back to the hand-measured values.
constexpr bool LEG_TARGETS_FROM_GEOMETRY = true;

// Hand-measured fallback (leg_servo_test): pulse for leg up (clear of the ball) and down (wheel pressed on the
// ball). 1500/1500 means that leg doesn't move.
constexpr int LEG_UP_US[MOTOR_COUNT]   = {1500, 1500, 1500};
constexpr int LEG_DOWN_US[MOTOR_COUNT] = {1500, 1500, 1500};

// ---- leg geometry: MEASURE (mm, degrees). 0 = not measured yet --------------------------------------------
// Each leg in its own vertical plane through the robot's centre axis (lib/balance/src/leg_geometry.h):
//   origin  the point where the robot's base sits on the ball (directly above the ball's centre)
//   u       horizontal, outward toward this leg       z   up
//   angle   the line servo shaft -> wheel axle, measured DOWN from horizontal-outward (0 = out, 90 = straight down)
// Wheel diameters come from motor_config.h (leg i carries motor i).
constexpr float BALL_DIAMETER_MM = 0;                   // tape the circumference, divide by pi
constexpr float LEG_PIVOT_U_MM[MOTOR_COUNT] = {0, 0, 0};  // centre axis -> servo output shaft, horizontally
constexpr float LEG_PIVOT_Z_MM[MOTOR_COUNT] = {0, 0, 0};  // servo shaft height above the base contact point (- = below)
constexpr float LEG_LEN_MM[MOTOR_COUNT]     = {0, 0, 0};  // servo shaft centre -> wheel axle centre, straight line

// Servo calibration, two points per servo (leg_servo_test shows the pulse): the pulse at a known leg angle A, and
// at another known angle B, as far apart as the leg can safely go (e.g. A = 0 horizontal, B = 90 straight down).
constexpr float LEG_CAL_US_A[MOTOR_COUNT]  = {0, 0, 0};
constexpr float LEG_CAL_DEG_A[MOTOR_COUNT] = {0, 0, 0};
constexpr float LEG_CAL_US_B[MOTOR_COUNT]  = {0, 0, 0};
constexpr float LEG_CAL_DEG_B[MOTOR_COUNT] = {90, 90, 90};

// TUNE on the ball.
constexpr float LEG_UP_DEG[MOTOR_COUNT] = {0, 0, 0};  // stowed: wheel well clear of the ball (MEASURE: safe angle)
constexpr float BASE_LIFT_MM    = 2;  // the wheels hold the base this far off the ball (0 = base stays seated)
constexpr float LEG_PRELOAD_DEG = 3;  // extra angle past that contact: how hard each leg presses

inline balance::LegGeom legGeom(int i) {
  balance::LegGeom g;
  g.pivotUMm = LEG_PIVOT_U_MM[i];
  g.pivotZMm = LEG_PIVOT_Z_MM[i];
  g.legLenMm = LEG_LEN_MM[i];
  g.wheelDiameterMm = MOTORS[i].wheelDiameterMm;
  return g;
}

inline balance::ServoCal legServoCal(int i) {
  balance::ServoCal c;
  c.usA = LEG_CAL_US_A[i];
  c.degA = LEG_CAL_DEG_A[i];
  c.usB = LEG_CAL_US_B[i];
  c.degB = LEG_CAL_DEG_B[i];
  return c;
}

// The up/down pulses the firmware actually uses, and where they came from.
struct LegTargets {
  bool fromGeometry = false;
  const char *why = "";                 // why the geometry wasn't used (empty when it was)
  int failedLeg = -1;                   // which leg stopped it, or -1
  balance::LegSolution sol[MOTOR_COUNT];
  float upDeg[MOTOR_COUNT] = {}, downDeg[MOTOR_COUNT] = {};
  float upUs[MOTOR_COUNT] = {}, downUs[MOTOR_COUNT] = {};
};

inline LegTargets legTargets() {
  LegTargets t;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    t.upUs[i] = LEG_UP_US[i];
    t.downUs[i] = LEG_DOWN_US[i];
  }
  if (!LEG_TARGETS_FROM_GEOMETRY) { t.why = "LEG_TARGETS_FROM_GEOMETRY is false"; return t; }
  if (!(BALL_DIAMETER_MM > 0))    { t.why = "BALL_DIAMETER_MM not set"; return t; }

  LegTargets g = t;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    t.failedLeg = i;
    balance::ServoCal cal = legServoCal(i);
    if (!cal.valid()) { t.why = "servo calibration (LEG_CAL_*) not set"; return t; }
    g.sol[i] = balance::legContactAngle(legGeom(i), BALL_DIAMETER_MM, BASE_LIFT_MM);
    t.sol[i] = g.sol[i];
    if (g.sol[i].status != balance::LegSolve::Ok) { t.why = balance::legSolveName(g.sol[i].status); return t; }
    g.upDeg[i] = LEG_UP_DEG[i];
    g.downDeg[i] = g.sol[i].angleDeg + LEG_PRELOAD_DEG;
    if (g.upDeg[i] >= g.downDeg[i]) { t.why = "LEG_UP_DEG is not above the contact angle"; return t; }
    g.upUs[i] = balance::servoUsForDeg(cal, g.upDeg[i]);
    g.downUs[i] = balance::servoUsForDeg(cal, g.downDeg[i]);
    bool inRange = g.upUs[i] >= LEG_SERVO_MIN_US && g.upUs[i] <= LEG_SERVO_MAX_US &&
                   g.downUs[i] >= LEG_SERVO_MIN_US && g.downUs[i] <= LEG_SERVO_MAX_US;
    if (!inRange) { t.why = "computed pulse outside LEG_SERVO_MIN_US..LEG_SERVO_MAX_US"; return t; }
  }
  g.fromGeometry = true;
  g.failedLeg = -1;
  g.why = "";
  return g;
}

inline balance::ArmingConfig armingConfig(bool clasp) {
  balance::ArmingConfig c;
  c.clasp = clasp;
  c.longPressMs = 1000;  // hold the stick button 1 s (disarmed) to raise the legs
  c.legSweepMs = 1000;   // one leg's full travel; three legs = 3 s
  c.settleMs = 300;      // after the last leg, before balancing
  return c;
}
