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
#include "leg_servo_pins.h"
#include "motor_config.h"

// ---- IMU mounting -------------------------------------------------------------------------------------------
// TUNE: identity = IMU flat, chip side up, printed +Y arrow toward Motor 1 (the front), +X to the right.
// Check with imu_monitor: leaning forward must give fwd > 0, leaning right must give right > 0.
inline balance::Mount imuMount() { return {}; }
constexpr float TILT_TAU_SEC = 0.5f;  // complementary filter time constant
// TUNE: the robot's balance point as the IMU reads it (deg), i.e. the tilt with its centre of mass right over the
// ball. Subtracted from every tilt reading in the robot firmware, so balancing, the 5 deg start check and the fall
// limit all work relative to it. Find it: legs clamped on the ball, hold the robot where it balances by itself
// (feels weightless) and read fwd/right in the log. imu_monitor shows the raw, untrimmed tilt.
constexpr float TILT_TRIM_FWD_DEG   = -3.9f;  // hand-measured -3.2; balance trials sat at median -0.7 and drifted back (2026-12-02)
constexpr float TILT_TRIM_RIGHT_DEG = -2.7f;  // hand-measured -0.9 -> -3.7 (leaned left); then median +1.0 with the backlash fix

// ---- wheel geometry ----------------------------------------------------------------------------------------
// Where each wheel sits around the body, degrees clockwise from the front seen from above (motor_config.h order).
constexpr float WHEEL_AZIMUTH_DEG[MOTOR_COUNT] = {0, 120, 240};
// TUNE: the wheels roll radially (along their legs); this picks which way along its leg +command pushes. Find it
// with the direction-test keys (f/b/l/r) on the ball: if the ball rolls the opposite way to the key, flip this. If only ONE wheel is wrong, fix that motor's motorReverse in motor_config.h instead
// (motors_all, robot lifted: at +cmd all three wheels' bottoms must move the same way, all inward or all outward).
constexpr bool WHEEL_DRIVE_FLIP = false;
// TUNE: true scales the bigger front wheel's command by 48/80 = 0.6 so all wheel surfaces run at the same speed,
// which the three radial wheels need to move the ball together (their surface speeds must add up to 0). With it
// off, M1 overran the others in the direction tests (2026-12-02) and the wheels fought and slipped. Its small
// commands only work with MOTOR_MIN_CMD lifting them past the motor's stall point.
constexpr bool WHEEL_MATCH_SURFACE_SPEED = true;
// TUNE: minimum power for any non-zero wheel command (motor::deadbandComp). Loaded on the ball, a motor barely
// turned at 30% (direction tests, 2026-12-02), so small balance commands did nothing. 0 = off.
constexpr float MOTOR_MIN_CMD = 0.25f;
// TUNE: below this command the compensation ramps up from 0 instead of applying MOTOR_MIN_CMD at once. Its slope
// near zero multiplies small commands by (MIN + (1 - MIN) * RAMP) / RAMP: 0.05 gave ~5.8x and the loop chattered at
// ~10 Hz (motors jerk, robot vibrates, gyro -> kd -> motors). 0.2 gives ~2x but small commands stayed below the
// stall point, so the wheels only moved once the lean reached 2-3 deg ("kicks in late"). 0.1 reacted early (best
// run) but jittered a lot; 0.15 in between.
constexpr float MOTOR_MIN_CMD_RAMP = 0.15f;
// TUNE: allowed command range per motor {lowest, highest}, applied to balance commands only (the direction and
// wheel tests stay uncapped: they measure the grip limit). Tried {0, 1} for M1 (never driven backward, coasting instead): leaned
// back, its wheel then stayed locked (wedged by the ball) and M2/M3 slipped, so the back push failed entirely
// (direction test, 2026-12-02). M1 alone jams when leaning back, so judge it in combined pushes with M2/M3.
// M2/M3 capped at 80%. At 65% (chosen when 0.8-0.9 slipped with leg 3 at 2-3 deg) the wheels gripped but topped
// out at ~330 mm/s, too slow to catch a fall past ~4 deg; leg 3 now presses 4 deg (balance trials, 2026-12-02).
// After the arm backlash fix, uncapped M2/M3 drove harder but the robot swung more (83% vs 92% within 5 deg), so
// back to 0.8 (2026-12-02).
constexpr float MOTOR_CMD_RANGE[MOTOR_COUNT][2] = {{-1.0f, 1.0f}, {-0.8f, 0.8f}, {-0.8f, 0.8f}};

inline void wheelGeometry(balance::WheelGeom g[MOTOR_COUNT]) {
  static_assert(MOTOR_COUNT == balance::WHEEL_COUNT, "drive mixing assumes three wheels");
  float d[MOTOR_COUNT], s[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) d[i] = MOTORS[i].wheelDiameterMm;
  balance::wheelSizeScales(d, s);  // the 80 mm front wheel gets 48/80 = 0.6 so surface speeds match
  if (!WHEEL_MATCH_SURFACE_SPEED)
    for (float &v : s) v = 1.0f;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    g[i].driveAngleDeg = balance::radialDriveAngle(WHEEL_AZIMUTH_DEG[i], WHEEL_DRIVE_FLIP);
    g[i].sizeScale = s[i];
  }
}

// ---- balance -----------------------------------------------------------------------------------------------
// TUNE: the kv term acts on the ball velocity low-passed with this time constant, so fast swings (handled by the
// tilt loop) average out and only sustained drift remains.
constexpr float DRIFT_FILTER_SEC = 0.5f;
// TUNE: while |sum of the three wheel surface speeds| exceeds this, a wheel is slipping and the ball velocity is
// solved from the other two (balance::ballVelocitySlipSafe). Gripping, the sum was a median 24 mm/s; slipping
// 350-580. Holding the estimate instead (first try) froze kv for most of every swing, 2026-12-02.
constexpr float DRIFT_SLIP_MM_S = 100.0f;

inline balance::BalanceGains balanceGains() {
  balance::BalanceGains g;
  g.kp = 1.0f / 4.0f;   // TUNE: full output at 4 deg past the deadband, with stronger dynamic leg press. 1/5 was the
                         // steadiest without it; 1/6 let leans grow bigger (fell); 1/4 + kd 0.015 slipped more
  g.kd = 0.011f;        // TUNE: per deg/s. 0.013 chattered (M2: 25 direction flips in 20 s); 0.01 let swings grow
                         // into large corrections; 0.03 made the wheels slip
  g.kv = 0.0011f;       // TUNE: per mm/s of DRIFT (ball velocity smoothed over DRIFT_FILTER_SEC); 0 = off. On the raw
                         // velocity, 0.0005-0.001 made every swing reverse harder (oscillation); smoothing leaves only
                         // the slow runaway drifts for it to brake. 0.0005 (smoothed) let a steady ~70 mm/s drift
                         // persist; 0.0008 let a backward drift reach ~145 mm/s before a fall. A drift running away one way = wrong sign.
  g.kpBoostDeg = 8.0f;  // TUNE: progressive kp, double gain at 8 deg of lean (balance::BalanceGains). One kp could
                         // not be both gentle near upright (jitter) and strong enough on big leans. 0 = off.
  g.deadbandDeg = 1.0f;  // TUNE: 0.3 (react earlier) made no measurable difference (2026-12-02)
  return g;
}

inline balance::Budget budget() {
  balance::Budget b;
  b.mode = balance::Budget::Priority;  // balance takes what it needs, the joystick gets the rest ('m' toggles)
  b.balanceMax = 0.7f;                 // Fixed mode only
  b.userMax = 0.3f;                    // TUNE: full stick = 30% output
  return b;
}

// TUNE: command ramp for the robot. 20/s (0 -> 100% in 50 ms) broke the wheels' grip: leaning left, M2/M3 spun at
// ~500 mm/s without moving the ball (2026-12-02). 6/s = 0 -> 100% in ~170 ms, still well inside a fall's timescale.
constexpr float ROBOT_SLEW_PER_SEC = 6.0f;

// ---- safety and arming -------------------------------------------------------------------------------------
inline balance::SupervisorConfig supervisorConfig() {
  balance::SupervisorConfig c;
  c.joystickTimeoutMs = 200;  // no packet for this long -> joystick input ignored (balancing continues)
  c.imuTimeoutMs = 20;        // no good IMU sample for this long -> motors off
  c.maxTiltDeg = 30;          // fallen over -> motors off, latched...
  c.rearmTiltDeg = 5;         // ...until stood back within this
  return c;
}
constexpr float ARM_MAX_TILT_DEG = 8;  // must be this close to the balance point to start (5 kept refusing hand-held starts)

// Direction tests (serial f/b/l/r, disarmed only): start at this push (+/- keys change it), for this long.
constexpr float    DIRTEST_CMD = 0.6f;
constexpr uint32_t DIRTEST_MS  = 800;

// ---- leg servos (robot_clasp build only) -------------------------------------------------------------------
// One Power HD 1501MG position servo per leg (leg i carries motor i).
// Power them from the 5 V buck, NOT the S3: each can draw ~2.5 A when stalled against the ball. Buck GND must
// also go to S3 GND. They move one at a time (leg 1, 2, 3 down; 3, 2, 1 up) to limit the buck's peak current.
// Signal pins: include/leg_servo_pins.h.
static_assert(LEG_SERVO_PIN_COUNT == MOTOR_COUNT, "one leg servo per motor");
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

// ---- leg geometry (mm, degrees). 0 = not measured yet -------------------------------------------------------
// Each leg in its own vertical plane through the robot's centre axis (lib/balance/src/leg_geometry.h):
//   origin  the point where the robot's base sits on the ball (directly above the ball's centre)
//   u       horizontal, outward toward this leg       z   up
// Angles here are HORN angles (what a level on the servo horn reads), DOWN from horizontal-outward (0 = out,
// 90 = straight down, negative = above). The wheel axle sits off the horn line; legHornToAxleDeg() converts to
// the shaft -> axle line that the geometry solver uses. Wheel diameters come from motor_config.h.
constexpr float BALL_DIAMETER_MM = 216.4f;                         // tape the circumference, divide by pi
constexpr float LEG_PIVOT_U_MM[MOTOR_COUNT] = {92.3f, 92.3f, 92.3f};  // centre axis -> servo output shaft, horizontally
constexpr float LEG_PIVOT_Z_MM[MOTOR_COUNT] = {40.6f, 40.6f, 40.6f};  // servo shaft height above the base contact point (- = below)
// Wheel axle centre relative to the servo shaft, in the horn's frame: along the horn line, and perpendicular to it
// (+ = below the horn line, toward the ball when the leg is lowered).
constexpr float LEG_AXLE_ALONG_HORN_MM[MOTOR_COUNT] = {112.212f, 112.212f, 112.212f};
constexpr float LEG_AXLE_BELOW_HORN_MM[MOTOR_COUNT] = {21.806f, 21.806f, 21.806f};

inline float legLenMm(int i) { return sqrtf(LEG_AXLE_ALONG_HORN_MM[i] * LEG_AXLE_ALONG_HORN_MM[i] +
                                            LEG_AXLE_BELOW_HORN_MM[i] * LEG_AXLE_BELOW_HORN_MM[i]); }
inline float legHornToAxleDeg(int i) {  // shaft -> axle line angle = horn angle + this (11.0 deg here)
  return atan2f(LEG_AXLE_BELOW_HORN_MM[i], LEG_AXLE_ALONG_HORN_MM[i]) * 57.2957795f;
}

// Servo calibration, two points per servo (leg_servo_test shows the pulse): the pulse at a known horn angle A, and
// at another known horn angle B, as far apart as the leg can safely go.
// Measured 2026-12-01 with a phone level on the horn after re-mounting each horn so 1500 us is ~10 deg below
// horizontal (smaller pulse = leg further down, ~8 us/deg). Re-measure if a horn is ever taken off its splines.
constexpr float LEG_CAL_US_A[MOTOR_COUNT]  = {1590, 1580, 1580};
constexpr float LEG_CAL_DEG_A[MOTOR_COUNT] = {-1.5f, 1.5f, 0.5f};
constexpr float LEG_CAL_US_B[MOTOR_COUNT]  = {1100, 1110, 1110};
constexpr float LEG_CAL_DEG_B[MOTOR_COUNT] = {60, 59, 60};

// TUNE on the ball.
constexpr float LEG_UP_DEG[MOTOR_COUNT] = {0, 0, 0};  // stowed horn angle: horizontal (30 deg above hits the chassis stop)
constexpr float BASE_LIFT_MM    = 2;  // the wheels hold the base this far off the ball (0 = base stays seated)
// Extra angle past contact, per leg: how hard each leg presses. 3 deg on all legs made the servos hum. Leg 1 at
// 2.5: M1 slipped at 1 deg. Legs 2/3 at 2: at 1 deg M2/M3 spun at ~500 mm/s without moving the ball when the
// robot leaned left (balance trial, 2026-12-02). Legs 2/3 at 3: on left pushes at equal commands M3 ran near its
// free speed (~390 mm/s, slipping) while M2 held ~324 (gripping), so leg 3 needed more press too. Leg 3 at 4:
// in the grip sweep left pushes stayed almost ineffective at 3 (M3 turned, the ball barely followed), 2026-12-02.
// Tried 4.5 and 5 (with an M2 backward boost): no better; at 5 M3 stalled driving backward. Each wheel jams one way
// if pressed too hard and slips the other way if pressed too lightly. Tried all legs +0.5 (3 / 3.5 / 4.5): M1 then
// jammed forward too (+17 mm/s at >0.4), so back to 2.5 / 3 / 4.
// Best before the arm backlash fix (2026-12-02): {2.5, 3, 4}. After the fix: 0 on all legs was by far the best run
// (92% of 20 s within 5 deg) but slipped on large corrections; 1 on all legs slipped less. Now a bit more,
// most on leg 1; then 1.75 on all with kp 1/4: more press and stiffer gains only moved the slip around. Best runs
// (92% of 20 s within 5 deg) were 0-1 deg with kp 1/5, so back to 1 on all legs.
constexpr float LEG_PRELOAD_DEG[MOTOR_COUNT] = {1, 1, 1};
// TUNE: effort press (balance::effortPressDeg): while the legs are down, a leg presses harder while its wheel
// drives hard, in either direction. Replaced a lean-based press, which never pressed leg 1 when M1 needed grip
// most (driving backward = robot leaning away from leg 1), 2026-12-02.
constexpr float LEG_EFFORT_PRESS_START   = 0.10f; // wheel command below which nothing is added (0.3: leg 1 rarely pressed; 0.2, 0.15 too late)
constexpr float LEG_EFFORT_PRESS_EXP     = 0.7f;  // ramp shape: 2 = quadratic, 1 = linear, < 1 = fastest early. 1.5: M1 at +0.63 got 1.6 deg and
                                                   // spun at 600 mm/s; 1.0 still slipped at +0.5..0.8 (2026-12-02)
// Only press while the wheel drives FORWARD (+command), where it slips. Driving backward a wheel jams when pressed
// hard: with press on both directions, M2/M3 at -0.5/-0.8 stalled at 0 mm/s while leg 3 pressed +4.2 (2026-12-02).
constexpr bool  LEG_EFFORT_PRESS_FORWARD_ONLY = true;
// Extra press at full command, per leg (quadratic in between; 0 = off). M2/M3 are capped at 0.8, where this gives
// 41% of the max: at 4 they peaked at 2.0 deg and still slipped on left pushes, so legs 2/3 get more.
constexpr float LEG_EFFORT_PRESS_MAX_DEG[MOTOR_COUNT] = {5.0f, 5.5f, 6.5f};  // leg 1 4 -> 5: M1 slipped worst (2026-12-02)

inline balance::LegGeom legGeom(int i) {
  balance::LegGeom g;
  g.pivotUMm = LEG_PIVOT_U_MM[i];
  g.pivotZMm = LEG_PIVOT_Z_MM[i];
  g.legLenMm = legLenMm(i);
  g.wheelDiameterMm = MOTORS[i].wheelDiameterMm;
  return g;
}

inline balance::ServoCal legServoCal(int i) {
  balance::ServoCal c;
  c.usA = LEG_CAL_US_A[i];
  c.degA = LEG_CAL_DEG_A[i] + legHornToAxleDeg(i);  // calibration is in shaft -> axle angles from here on
  c.usB = LEG_CAL_US_B[i];
  c.degB = LEG_CAL_DEG_B[i] + legHornToAxleDeg(i);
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
    g.upDeg[i] = LEG_UP_DEG[i] + legHornToAxleDeg(i);
    g.downDeg[i] = g.sol[i].angleDeg + LEG_PRELOAD_DEG[i];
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

// Serial 's' (stow, then recalibrate): each leg is sent straight to its up pulse, leg 3, 2, 1, this far apart (the
// servo crosses its ~60 deg of travel in ~0.2 s), then the gyro calibration starts once they've been still this long.
constexpr uint32_t STOW_STEP_MS   = 600;
constexpr uint32_t STOW_SETTLE_MS = 700;

inline balance::ArmingConfig armingConfig(bool clasp) {
  balance::ArmingConfig c;
  c.clasp = clasp;
  c.longPressMs = 1000;  // hold the stick button 1 s (disarmed) to raise the legs
  c.legSweepMs = 1000;   // one leg's full travel; three legs = 3 s
  c.settleMs = 300;      // after the last leg, before balancing
  c.stowFirst = true;    // start press: stow the legs, recalibrate the gyro (legs up, robot still), lower, balance
  return c;
}
