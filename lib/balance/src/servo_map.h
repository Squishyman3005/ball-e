// Maps a -1..1 wheel command to a servo pulse width. Pure C++.
//
// Continuous (360) servo: stops at stopUs, does nothing within +-deadbandUs of it, and speeds up toward
// stopUs +- spanUs. Commands are mapped past the deadband so small corrections still turn the wheel; measure
// stopUs and deadbandUs with the servo_cal firmware.
// Standard (180) position servo: stopUs = center, deadbandUs = 0, minCmd = 0 -> plain linear angle.
#pragma once
#include "frame.h"

namespace balance {

struct ServoMap {
  float stopUs = 1500;    // pulse at which this servo stands still
  float deadbandUs = 30;  // half-width of the no-motion zone around stopUs
  float spanUs = 500;     // full speed at stopUs +- spanUs
  float minCmd = 0.02f;   // |command| below this = stop exactly (no creeping)
  bool  reverse = false;  // flip if +1 spins the wheel the wrong way

  float pulseUs(float cmd) const {
    cmd = clampf(cmd, -1.0f, 1.0f);
    if (reverse) cmd = -cmd;
    if (fabsf(cmd) < minCmd) return stopUs;
    float mag = deadbandUs + (fabsf(cmd) - minCmd) / (1.0f - minCmd) * (spanUs - deadbandUs);
    return cmd > 0 ? stopUs + mag : stopUs - mag;
  }
};

}  // namespace balance
