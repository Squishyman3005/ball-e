// Balance controller, wheel mixer (output budget), and safety supervisor. Pure C++, robot frame (see frame.h).
#pragma once
#include "frame.h"
#include "tilt.h"

namespace balance {

// PD on tilt, plus ball-velocity feedback. A ball balancer stays up by driving the ball under its center of mass:
// leaning forward means "drive forward", so the output vector points the way the robot leans. Tilt alone holds it
// upright but lets it drift, and a drift keeps speeding up until a correction needs more grip than the wheels
// have. The velocity term stops that: like the cart velocity gain of a cart-pole, it has the SAME sign as kp: to
// stop drifting forward the ball is first pushed further forward, so the robot leans back and then brakes.
// Output length <= 1.
struct BalanceGains {
  float kp = 1.0f / 15.0f;  // per degree: full output at 15 deg of lean (deliberately soft for the servo test)
  float kd = 0.0f;          // per deg/s: damping, start at 0 and raise when tuning on real motors
  float kv = 0.0f;          // per mm/s of ball velocity (drive frame, see drive.h ballVelocity()); 0 = off
  // Progressive kp: the lean term's gain grows with the lean, kp * (1 + |lean| / kpBoostDeg), so corrections stay
  // gentle near upright and get much stronger on big leans (e.g. 8: double gain at 8 deg). 0 = off.
  float kpBoostDeg = 0.0f;
  float deadbandDeg = 1.0f; // ignore lean smaller than this (no twitching when level); applied without a jump
};

// Push vectors may exceed length 1 (up to this): the motor-output limit is applied per wheel AFTER mixing and
// wheel-size scaling (drive.h wheelCommands() scales all wheels down together), so a wheel whose command is scaled
// down for its size can still reach full output when a big correction needs it.
constexpr float BALANCE_PUSH_LIMIT = 2.0f;

// ballVelMmS: the ball's rolling velocity in the drive frame (x = right, y = forward), from the wheel encoders.
// Output length <= BALANCE_PUSH_LIMIT.
Vec2 balanceCommand(const Tilt &t, const BalanceGains &g, Vec2 ballVelMmS = {});

// One wheel. driveAngleDeg = direction this wheel pushes the robot when given +1, measured from forward toward
// right, seen from above (0 = pushes forward, 90 = pushes right). The final robot has three wheels 120 deg apart;
// their drive angles depend on how the omni-wheels meet the ball (this robot's radial wheels push along their own
// leg: drive.h radialDriveAngle()), so set them from the real geometry.
struct Wheel {
  float driveAngleDeg = 0;
};

float project(Vec2 v, const Wheel &w);  // how much of v this wheel is responsible for, -1..1

// How each wheel's -1..1 output is shared between balancing and the user's joystick.
//   Fixed:    balance gets up to balanceMax, the user up to userMax. Predictable, but the user's share is
//             reserved even when balance needs more.
//   Priority: balance takes what it needs (up to BALANCE_PUSH_LIMIT); the user gets the headroom left below 1,
//             capped at userMax. The user can never take output balance needs.
struct Budget {
  enum Mode { Fixed, Priority } mode = Priority;
  float balanceMax = 0.7f;  // Fixed mode only
  float userMax = 0.3f;     // both modes: full joystick deflection = this much output
};

struct WheelOutput {
  float balance = 0, user = 0, total = 0;  // total = balance + user, -BALANCE_PUSH_LIMIT..BALANCE_PUSH_LIMIT
};

WheelOutput mix(Vec2 balanceCmd, Vec2 userCmd, const Wheel &w, const Budget &b);

// Decides whether the motors may run at all, and whether joystick input is trusted. Times in ms.
struct SupervisorConfig {
  uint32_t joystickTimeoutMs = 200;  // no packet for this long -> user command forced to 0
  uint32_t imuTimeoutMs = 20;        // no good IMU sample for this long -> motors off
  float    maxTiltDeg = 30;          // lean beyond this = fallen over -> motors off (latched)
  float    rearmTiltDeg = 5;         // ...until the robot is brought back within this
};

class Supervisor {
public:
  enum Reason { Ok, NoImuYet, ImuTimeout, TiltLimit };

  explicit Supervisor(SupervisorConfig c = {}) : c_(c) {}

  void imuSample(uint32_t nowMs) { lastImu_ = nowMs; haveImu_ = true; }
  void joystickPacket(uint32_t nowMs) { lastJoy_ = nowMs; haveJoy_ = true; }
  void update(uint32_t nowMs, const Tilt &t);

  bool   motorsEnabled() const { return reason_ == Ok; }
  bool   userEnabled() const { return motorsEnabled() && joyFresh_; }
  Reason reason() const { return reason_; }
  static const char *reasonName(Reason r);

private:
  SupervisorConfig c_;
  uint32_t lastImu_ = 0, lastJoy_ = 0;
  bool     haveImu_ = false, haveJoy_ = false, joyFresh_ = false, tiltLatched_ = false;
  Reason   reason_ = NoImuYet;
};

}  // namespace balance
