// Tunables for the robot firmware (src/robot). Units and sign conventions: lib/balance/src/frame.h.
#pragma once
#include "control.h"
#include "frame.h"

// IMU flat, chip side up, printed +Y arrow toward the robot's front (+X to the right).
inline balance::Mount imuMount() { return {}; }

// Single test wheel at the front, pushing forward. The final robot has three wheels 120 deg apart.
inline balance::Wheel testWheel() { return {0.0f}; }

inline balance::BalanceGains balanceGains() {
  balance::BalanceGains g;
  g.kp = 1.0f / 15.0f;  // full output at 15 deg of lean
  g.kd = 0.0f;
  g.deadbandDeg = 1.0f;
  return g;
}

inline balance::Budget budget() {
  balance::Budget b;
  b.mode = balance::Budget::Priority;  // 'm' over serial toggles Fixed/Priority at runtime
  b.balanceMax = 0.7f;
  b.userMax = 0.3f;
  return b;
}

inline balance::SupervisorConfig supervisorConfig() { return {}; }  // 200 ms joystick, 20 ms IMU, 30 deg tilt

constexpr float TILT_TAU_SEC = 0.5f;  // complementary filter time constant
