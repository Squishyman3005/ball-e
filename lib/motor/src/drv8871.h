// DRV8871 H-bridge command mapping. Pure C++ (no Arduino), unit-tested natively in test/test_motor.
//
// The DRV8871 has no PWM/DIR pins, just IN1 and IN2:
//   IN1 IN2   outputs
//    0   0    coast (both outputs off, the motor spins freely; the chip sleeps after ~1 ms)
//    1   0    forward  (OUT1 high, OUT2 low)
//    0   1    reverse
//    1   1    brake    (both low-side FETs on, the motor is shorted and stops quickly)
// Speed comes from PWMing one input. Two ways to do that:
//   Fast decay (drive/coast): forward = IN1 PWM at duty d, IN2 = 0. Off-time coasts.
//   Slow decay (drive/brake): forward = IN1 = 1, IN2 PWM at 1-d. Off-time brakes, so speed follows duty much
//     more linearly and the motor holds against load: better for balancing. Command 0 then means "brake".
#pragma once
#include <math.h>

namespace motor {

enum class Decay { Fast, Slow };

// Fraction of each PWM period that each input is held high, 0..1.
struct BridgeDuty {
  float in1;
  float in2;
};

inline BridgeDuty coast() { return {0, 0}; }
inline BridgeDuty brake() { return {1, 1}; }

// cmd: -1 (full reverse) .. +1 (full forward); out-of-range values are clamped.
inline BridgeDuty bridge(float cmd, Decay decay, bool reverse = false) {
  if (!(cmd == cmd)) cmd = 0;  // NaN -> 0
  if (cmd > 1) cmd = 1;
  if (cmd < -1) cmd = -1;
  if (reverse) cmd = -cmd;
  float d = fabsf(cmd);
  if (decay == Decay::Fast) return cmd >= 0 ? BridgeDuty{d, 0} : BridgeDuty{0, d};
  return cmd >= 0 ? BridgeDuty{1, 1 - d} : BridgeDuty{1 - d, 1};
}

// Moves `current` toward `target` by at most maxStep (rate limiting, protects the gearbox and supply).
inline float slew(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

// Static-friction (deadband) compensation: a loaded gearmotor barely turns below some power, so commands are
// lifted above that: |out| = minCmd + (1 - minCmd) * |cmd| for |cmd| >= rampBelow, same sign. Below rampBelow
// the output ramps linearly from 0 to that value, so it stays continuous: a command jittering around zero must
// not flip the motor between +minCmd and -minCmd (that made the wheels shudder in place). cmd is clamped to -1..1.
inline float deadbandComp(float cmd, float minCmd, float rampBelow = 0.05f) {
  if (!(cmd == cmd)) return 0;  // NaN -> off
  if (cmd > 1) cmd = 1;
  if (cmd < -1) cmd = -1;
  float mag = cmd < 0 ? -cmd : cmd;
  float atRamp = minCmd + (1 - minCmd) * rampBelow;
  float out = mag >= rampBelow ? minCmd + (1 - minCmd) * mag : mag * atRamp / rampBelow;
  return cmd < 0 ? -out : out;
}

}  // namespace motor
