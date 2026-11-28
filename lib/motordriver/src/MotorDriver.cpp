#include "MotorDriver.h"
#include <Arduino.h>

bool MotorDriver::begin(int in1, int in2, bool reverse, uint32_t pwmHz, uint8_t pwmBits) {
  in1_ = in1;
  in2_ = in2;
  reverse_ = reverse;
  full_ = 1u << pwmBits;
  bool a = ledcAttach(in1, pwmHz, pwmBits);
  if (a) ledcWrite(in1, 0);  // low right away, before the second pin is even tried
  bool b = ledcAttach(in2, pwmHz, pwmBits);
  if (b) ledcWrite(in2, 0);
  ok_ = a && b;
  return ok_;
}

void MotorDriver::write(const motor::BridgeDuty &d) {
  if (!ok_) return;
  ledcWrite(in1_, (uint32_t)(d.in1 * full_ + 0.5f));
  ledcWrite(in2_, (uint32_t)(d.in2 * full_ + 0.5f));
}

void MotorDriver::set(float cmd, motor::Decay decay) { write(motor::bridge(cmd, decay, reverse_)); }
void MotorDriver::coast() { write(motor::coast()); }
void MotorDriver::brake() { write(motor::brake()); }
