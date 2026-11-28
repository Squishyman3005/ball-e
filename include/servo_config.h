// Test "front wheel" stand-in: Power HD 1501MG standard POSITION servo (~165 deg over ~800-2200 us, 4.8-6 V)
// on the robot board (ESP32-S3).
// It is a gauge, not a wheel: the wheel command -1..1 is shown as an angle, 0 = centered, +1 = ~40 deg one way,
// -1 = ~40 deg the other way. Tape a pointer to the horn so direction and size are easy to read.
// Wiring: signal -> GPIO17, power -> separate 5 V supply, GND -> that supply's GND AND an S3 GND (common ground).
#pragma once
#include "servo_map.h"

constexpr int      SERVO_PIN      = 17;
constexpr int      SERVO_MIN_US   = 800;   // 1501MG travel limits (Pololu spec): never command beyond these
constexpr int      SERVO_MAX_US   = 2200;
constexpr uint32_t SERVO_HZ       = 50;  // standard hobby-servo frame: one pulse every 20 ms
constexpr uint8_t  SERVO_PWM_BITS = 14;  // ESP32-S3 LEDC maximum (20 ms / 16384 = ~1.2 us steps). 16 fails ledcAttach.

// Position servo: linear, no dead zone to skip. The 1501MG moves ~165 deg over 1400 us (~0.118 deg/us), so
// 333 us is ~40 deg each way, well inside its travel. For a continuous (360) servo instead, set
// stopUs/deadbandUs from the servo_cal firmware and spanUs = 500, minCmd = 0.02.
inline balance::ServoMap servoMap() {
  balance::ServoMap m;
  m.stopUs     = 1500;   // center position (re-seat the horn so this points straight ahead)
  m.deadbandUs = 0;
  m.spanUs     = 333;    // ~+-40 deg at full command
  m.minCmd     = 0;      // every command shows, however small
  m.reverse    = false;  // flip if "forward" swings the pointer backward
  return m;
}
