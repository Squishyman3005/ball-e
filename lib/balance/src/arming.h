// When the motors may run, and (clasp build) where the leg servos are. Pure C++, times in ms (millis()).
//
// Button = the joystick stick button (JoystickPacket.pressed; treat a stale joystick as "not pressed").
//   Press while Balancing (or Lowering/Settling)  -> Disarmed at once, on the press itself.
//   Short press (released within longPressMs) while Disarmed:
//     clasp + stowFirst: -> start request: caller stows + recalibrates, then startLowering() (see ArmingConfig)
//     fixed legs:  -> Balancing, if ready (calibrated, supervisor ok, upright)
//     clasp:       -> Lowering (one leg at a time) -> Settling -> Balancing, if ready
//   Long press (held longPressMs) while Disarmed, clasp only: -> Raising (one leg at a time, reverse order).
// A fall or IMU fault (supervisor not ok) while Balancing -> Disarmed. Legs stay where they are on any disarm, so a
// clasped robot stays clamped to the ball while someone holds it. A stale joystick does NOT disarm: the main loop
// just stops applying user input.
#pragma once
#include <stdint.h>

namespace balance {

struct ArmingConfig {
  bool     clasp = false;       // leg servos fitted (robot_clasp build)
  uint32_t longPressMs = 1000;
  uint32_t legSweepMs = 1000;   // time for ONE leg to travel fully up<->down; legs move one at a time
  uint32_t settleMs = 300;      // pause after the last leg reaches the ball, before balancing starts
  // clasp only: a start press (button short press / serial '1') while disarmed doesn't lower the legs itself; it
  // raises a start request (takeStartRequest()) for the caller to stow the legs and recalibrate the gyro first,
  // then call startLowering(). A press while that runs comes back as another request: the caller cancels.
  bool     stowFirst = false;
};

struct ArmingInputs {
  uint32_t nowMs = 0;
  bool     button = false;      // current button level
  bool     calibrated = false;  // gyro bias measured
  bool     safe = false;        // Supervisor::motorsEnabled(): IMU fresh, not fallen over
  bool     upright = false;     // lean small enough to start balancing
};

class Arming {
 public:
  static constexpr int LEGS = 3;
  enum State { Disarmed, Lowering, Settling, Balancing, Raising };
  // Why the last arm/clasp request was refused (None if it wasn't).
  enum Refusal { None, NotCalibrated, NotSafe, NotUpright, LegsNotFitted };

  explicit Arming(ArmingConfig c = {}) : c_(c) {}

  void update(const ArmingInputs &in);

  // The same as a short press of the button (serial '1').
  void requestToggle(const ArmingInputs &in) { shortPress(in); }
  void kill();                                // serial '0': -> Disarmed now, legs hold
  void requestLower(const ArmingInputs &in);  // serial 'd': lower the legs without balancing afterwards
  void requestRaise(uint32_t nowMs);          // serial 'u' / long press
  // The legs were driven straight to their up position from outside the sweep (main.cpp stow, serial 's'), e.g.
  // at boot when the servos may still hold the legs down: record them as up, with pulses on. Disarmed only.
  void markStowed();
  // stowFirst: true once per start press while disarmed (and clears it).
  bool takeStartRequest() { bool r = startRequested_; startRequested_ = false; return r; }
  // stowFirst: the caller has stowed and calibrated: lower the legs and balance, if ready (else lastRefusal()).
  void startLowering(const ArmingInputs &in);

  State   state() const { return state_; }
  bool    motorsOn() const { return state_ == Balancing; }
  Refusal lastRefusal() const { return refusal_; }
  void    clearRefusal() { refusal_ = None; }

  float legPosition(int i) const { return (i >= 0 && i < LEGS) ? leg_[i] : 0; }  // 0 = up, 1 = down (on the ball)
  bool  legsDown() const;
  bool  legsUp() const;
  int   movingLeg() const;                     // index of the leg moving now, -1 if none
  bool  legsActive() const { return legsActive_; }  // false until the legs first move: servos get no pulses

  static const char *stateName(State s);
  static const char *refusalName(Refusal r);

 private:
  bool ready(const ArmingInputs &in);  // sets refusal_
  void shortPress(const ArmingInputs &in);
  void moveLegs(uint32_t nowMs);
  void startMove(State s, uint32_t nowMs);

  ArmingConfig c_;
  State    state_ = Disarmed;
  Refusal  refusal_ = None;
  float    leg_[LEGS] = {0, 0, 0};
  bool     legsActive_ = false;
  bool     armAfterLowering_ = false;
  bool     startRequested_ = false;
  bool     lastButton_ = false, pressConsumed_ = false, longFired_ = false;
  uint32_t pressAtMs_ = 0, lastMoveMs_ = 0, settleAtMs_ = 0;
};

}  // namespace balance
