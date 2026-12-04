#include "control.h"

namespace balance {

static constexpr float DEG_TO_RAD_F = 0.01745329252f;

static float applyDeadband(float v, float band) {  // continuous: output starts from 0 at the band edge
  if (v > band) return v - band;
  if (v < -band) return v + band;
  return 0;
}

Vec2 balanceCommand(const Tilt &t, const BalanceGains &g, Vec2 ballVelMmS) {
  Vec2 out;
  float kp = g.kp;
  if (g.kpBoostDeg > 0) kp *= 1.0f + sqrtf(t.fwd * t.fwd + t.right * t.right) / g.kpBoostDeg;
  out.x = kp * applyDeadband(t.right, g.deadbandDeg) + g.kd * t.rightRate + g.kv * ballVelMmS.x;
  out.y = kp * applyDeadband(t.fwd, g.deadbandDeg) + g.kd * t.fwdRate + g.kv * ballVelMmS.y;
  return clampLength(out, BALANCE_PUSH_LIMIT);
}

float project(Vec2 v, const Wheel &w) {
  float a = w.driveAngleDeg * DEG_TO_RAD_F;
  return v.x * sinf(a) + v.y * cosf(a);
}

WheelOutput mix(Vec2 balanceCmd, Vec2 userCmd, const Wheel &w, const Budget &b) {
  WheelOutput o;
  float user = project(clampLength(userCmd, 1.0f), w) * b.userMax;
  if (b.mode == Budget::Fixed) {
    o.balance = clampf(project(balanceCmd, w), -b.balanceMax, b.balanceMax);
    o.user = user;
  } else {
    o.balance = clampf(project(balanceCmd, w), -BALANCE_PUSH_LIMIT, BALANCE_PUSH_LIMIT);
    float headroom = fmaxf(0.0f, 1.0f - fabsf(o.balance));
    o.user = clampf(user, -headroom, headroom);
  }
  o.total = clampf(o.balance + o.user, -BALANCE_PUSH_LIMIT, BALANCE_PUSH_LIMIT);
  return o;
}

void Supervisor::update(uint32_t now, const Tilt &t) {
  joyFresh_ = haveJoy_ && (uint32_t)(now - lastJoy_) <= c_.joystickTimeoutMs;

  float lean = sqrtf(t.fwd * t.fwd + t.right * t.right);
  if (lean > c_.maxTiltDeg) tiltLatched_ = true;
  else if (lean < c_.rearmTiltDeg) tiltLatched_ = false;

  if (!haveImu_)                                           reason_ = NoImuYet;
  else if ((uint32_t)(now - lastImu_) > c_.imuTimeoutMs)   reason_ = ImuTimeout;
  else if (tiltLatched_)                                   reason_ = TiltLimit;
  else                                                     reason_ = Ok;
}

const char *Supervisor::reasonName(Reason r) {
  switch (r) {
    case Ok:         return "ok";
    case NoImuYet:   return "no-imu-yet";
    case ImuTimeout: return "imu-timeout";
    case TiltLimit:  return "tilt-limit";
  }
  return "?";
}

}  // namespace balance
