// Hardware quadrature decoder on the ESP32 pulse counter (PCNT) peripheral: counts every edge of A and B (x4) in
// hardware, so no counts are lost to interrupt latency at full motor speed. The 16-bit hardware counter is
// accumulated in software into a 32-bit total. The ESP32-S3 has 4 PCNT units: enough for the robot's 3 motors.
#pragma once
#include <stdint.h>
#include "driver/pulse_cnt.h"

class QuadEncoder {
 public:
  // glitchNs: pulses shorter than this are ignored (noise from motor PWM). Max ~12700 ns.
  // reverse: flip the counting direction (same as swapping the A and B wires).
  // pullups: enable internal pull-ups, for encoders with open-collector outputs.
  bool begin(int pinA, int pinB, bool reverse = false, uint32_t glitchNs = 1000, bool pullups = true);
  int32_t count() const;
  void reset();
  int levelA() const;
  int levelB() const;
  bool ok() const { return unit_ != nullptr; }

 private:
  pcnt_unit_handle_t unit_ = nullptr;
  int pinA_ = -1, pinB_ = -1;
};
