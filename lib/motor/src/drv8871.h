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

}  // namespace motor
