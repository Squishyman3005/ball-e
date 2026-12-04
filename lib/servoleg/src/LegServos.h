// Three hobby position servos on the ESP32-S3 MCPWM peripheral (ESP-IDF 5 driver, Arduino core 3.x).
// MCPWM, not LEDC: the motors already use 6 of the S3's 8 LEDC channels. One MCPWM group = one 50 Hz timer and
// three operators, exactly one per servo.
// Safe by default: after begin() the outputs are held LOW (no pulses) until writeUs(). Note: the 1501MGs on this
// robot keep holding their last position without pulses (measured), so "released" means no signal, not limp.
#pragma once
#include <stdint.h>
#include "driver/mcpwm_prelude.h"

class LegServos {
 public:
  static constexpr int COUNT = 3;

  // minUs/maxUs: hard pulse limits, every write is clamped to them (Power HD 1501MG: 800..2200 us).
  bool begin(const int pins[COUNT], int minUs, int maxUs);
  void writeUs(int i, float us);  // starts pulses on that output if it was released
  void release(int i);            // output held low: no pulses, the servo stops holding
  void releaseAll();
  bool ok() const { return ok_; }

 private:
  mcpwm_timer_handle_t timer_ = nullptr;
  mcpwm_cmpr_handle_t  cmp_[COUNT] = {};
  mcpwm_gen_handle_t   gen_[COUNT] = {};
  bool released_[COUNT] = {true, true, true};
  int  minUs_ = 1000, maxUs_ = 2000;
  bool ok_ = false;
};
