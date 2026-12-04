#include "arming.h"

namespace balance {

bool Arming::legsDown() const {
  for (float p : leg_) if (p < 1.0f) return false;
  return true;
}

bool Arming::legsUp() const {
  for (float p : leg_) if (p > 0.0f) return false;
  return true;
}

int Arming::movingLeg() const {
  if (state_ == Lowering) {
    for (int i = 0; i < LEGS; i++) if (leg_[i] < 1.0f) return i;
  } else if (state_ == Raising) {
    for (int i = LEGS - 1; i >= 0; i--) if (leg_[i] > 0.0f) return i;
  }
  return -1;
}

bool Arming::ready(const ArmingInputs &in) {
  if (!in.calibrated)   refusal_ = NotCalibrated;
  else if (!in.safe)    refusal_ = NotSafe;
  else if (!in.upright) refusal_ = NotUpright;
  else                  refusal_ = None;
  return refusal_ == None;
}

void Arming::startMove(State s, uint32_t nowMs) {
  state_ = s;
  lastMoveMs_ = nowMs;
  legsActive_ = true;
}

void Arming::shortPress(const ArmingInputs &in) {
  if (state_ != Disarmed) { state_ = Disarmed; return; }  // any press while active stops everything
  if (c_.clasp && c_.stowFirst) { startRequested_ = true; return; }
  if (!ready(in)) return;
  if (c_.clasp && !legsDown()) {
    armAfterLowering_ = true;
    startMove(Lowering, in.nowMs);
  } else {
    state_ = Balancing;
  }
}

void Arming::startLowering(const ArmingInputs &in) {
  if (state_ != Disarmed || !ready(in)) return;
  if (c_.clasp && !legsDown()) {
    armAfterLowering_ = true;
    startMove(Lowering, in.nowMs);
  } else {
    state_ = Balancing;
  }
}

void Arming::kill() { state_ = Disarmed; startRequested_ = false; }

void Arming::requestLower(const ArmingInputs &in) {
  if (!c_.clasp) { refusal_ = LegsNotFitted; return; }
  if (state_ != Disarmed || legsDown()) return;
  armAfterLowering_ = false;
  startMove(Lowering, in.nowMs);
}

void Arming::requestRaise(uint32_t nowMs) {
  if (!c_.clasp) { refusal_ = LegsNotFitted; return; }
  if (state_ != Disarmed || legsUp()) return;
  startMove(Raising, nowMs);
}

void Arming::markStowed() {
  if (state_ != Disarmed) return;
  for (float &p : leg_) p = 0;
  legsActive_ = true;
}

// One leg at a time: Lowering moves the first leg that isn't down yet (0, 1, 2), Raising the last one that isn't
// up yet (2, 1, 0). A leg that has finished holds its position.
void Arming::moveLegs(uint32_t nowMs) {
  uint32_t dt = nowMs - lastMoveMs_;
  lastMoveMs_ = nowMs;
  float step = c_.legSweepMs ? (float)dt / (float)c_.legSweepMs : 1.0f;
  int i = movingLeg();
  if (i >= 0) {
    if (state_ == Lowering) { leg_[i] += step; if (leg_[i] > 1.0f) leg_[i] = 1.0f; }
    else                    { leg_[i] -= step; if (leg_[i] < 0.0f) leg_[i] = 0.0f; }
  }
  if (state_ == Lowering && legsDown()) {
    if (armAfterLowering_) { state_ = Settling; settleAtMs_ = nowMs; }
    else                   state_ = Disarmed;
  } else if (state_ == Raising && legsUp()) {
    state_ = Disarmed;
  }
}

void Arming::update(const ArmingInputs &in) {
  // Button: a press stops anything that is running, on the press itself. While disarmed, a release before
  // longPressMs is a short press; holding for longPressMs is a long press (fires once, while still held).
  bool rising = in.button && !lastButton_, falling = !in.button && lastButton_;
  lastButton_ = in.button;
  if (rising) {
    pressAtMs_ = in.nowMs;
    longFired_ = false;
    pressConsumed_ = state_ != Disarmed;
    if (pressConsumed_) state_ = Disarmed;
  }
  if (in.button && !pressConsumed_ && !longFired_ && (uint32_t)(in.nowMs - pressAtMs_) >= c_.longPressMs) {
    longFired_ = true;
    if (c_.clasp) requestRaise(in.nowMs);
  }
  if (falling && !pressConsumed_ && !longFired_) shortPress(in);

  // A fall or IMU fault stops balancing and any arm sequence. Leg moves (motors off) may finish.
  if (!in.safe && (state_ == Balancing || state_ == Settling || (state_ == Lowering && armAfterLowering_)))
    state_ = Disarmed;

  if (state_ == Lowering || state_ == Raising) moveLegs(in.nowMs);

  if (state_ == Settling && (uint32_t)(in.nowMs - settleAtMs_) >= c_.settleMs)
    state_ = ready(in) ? Balancing : Disarmed;
}

const char *Arming::stateName(State s) {
  switch (s) {
    case Disarmed:  return "disarmed";
    case Lowering:  return "lowering";
    case Settling:  return "settling";
    case Balancing: return "balancing";
    case Raising:   return "raising";
  }
  return "?";
}

const char *Arming::refusalName(Refusal r) {
  switch (r) {
    case None:          return "none";
    case NotCalibrated: return "gyro not calibrated yet";
    case NotSafe:       return "not safe (IMU fault or fallen over: stand it upright)";
    case NotUpright:    return "not upright";
    case LegsNotFitted: return "no leg servos in this build";
  }
  return "?";
}

}  // namespace balance
