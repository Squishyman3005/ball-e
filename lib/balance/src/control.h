// Balance controller, wheel mixer (output budget), and safety supervisor. Pure C++, robot frame (see frame.h).
#pragma once
#include "frame.h"
#include "tilt.h"

namespace balance {

// PD on tilt. A ball balancer stays up by driving the ball under its center of mass: leaning forward means
// "drive forward", so the output vector points the way the robot leans. Output length <= 1.
struct BalanceGains {
  float kp = 1.0f / 15.0f;  // per degree: full output at 15 deg of lean (deliberately soft for the servo test)
  float kd = 0.0f;          // per deg/s: damping, start at 0 and raise when tuning on real motors
  float deadbandDeg = 1.0f; // ignore lean smaller than this (no twitching when level); applied without a jump
};

Vec2 balanceCommand(const Tilt &t, const BalanceGains &g);

// One wheel. driveAngleDeg = direction this wheel pushes the robot when given +1, measured from forward toward
// right, seen from above (0 = pushes forward, 90 = pushes right). The final robot has three wheels 120 deg apart;
// their drive angles depend on how the omni-wheels meet the ball (radial mounting pushes along the wheel's position
// around the body, tangential mounting 90 deg off it: drive.h), so set them from the real geometry.
struct Wheel {
  float driveAngleDeg = 0;
};

float project(Vec2 v, const Wheel &w);  // how much of v this wheel is responsible for, -1..1

// How each wheel's -1..1 output is shared between balancing and the user's joystick.
//   Fixed:    balance gets up to balanceMax, the user up to userMax. Predictable, but the user's share is
//             reserved even when balance needs more.
//   Priority: balance takes what it needs (up to 1); the user gets the leftover headroom, capped at userMax.
//             The user can never take output balance needs.
struct Budget {
  enum Mode { Fixed, Priority } mode = Priority;
  float balanceMax = 0.7f;  // Fixed mode only
  float userMax = 0.3f;     // both modes: full joystick deflection = this much output
};

struct WheelOutput {
  float balance = 0, user = 0, total = 0;  // total = balance + user, -1..1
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
