// One DRV8871 H-bridge driven from two ESP32 LEDC PWM pins (Arduino core 3.x). The command math lives in
// lib/motor (drv8871.h, unit-tested on the PC); this class only owns the pins and writes the duties.
// Safe by default: begin() leaves the bridge coasting, and until begin() succeeds every call is a no-op.
#pragma once
#include <stdint.h>
#include "drv8871.h"

class MotorDriver {
 public:
  // Attaches both pins to LEDC and coasts the bridge. reverse: flip the direction (+cmd turns the other way).
  // Returns false if a pin couldn't be attached; the bridge then stays inert (whatever pin did attach is low).
  bool begin(int in1, int in2, bool reverse, uint32_t pwmHz, uint8_t pwmBits);

  // cmd -1..1 (clamped, NaN = 0). Slow decay holds/brakes at 0; use coast() for a freely turning stop.
  void set(float cmd, motor::Decay decay = motor::Decay::Slow);
  void coast();
  void brake();

  bool ok() const { return ok_; }
  int in1() const { return in1_; }
  int in2() const { return in2_; }

 private:
  void write(const motor::BridgeDuty &d);
  int in1_ = -1, in2_ = -1;
  bool reverse_ = false, ok_ = false;
  uint32_t full_ = 0;  // 2^bits: writing this holds a pin high for the whole period
};
