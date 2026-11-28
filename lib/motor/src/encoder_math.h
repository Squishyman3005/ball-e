// Quadrature encoder arithmetic. Pure C++, unit-tested natively in test/test_motor.
#pragma once
#include <stdint.h>

namespace motor {

// Counts per motor-shaft revolution with full (x4) quadrature decoding: every edge on A and on B counts.
constexpr int countsPerMotorRev(int pulsesPerRevPerChannel) { return pulsesPerRevPerChannel * 4; }

// Signed count difference, correct even when the 32-bit counter wraps.
inline int32_t countDelta(int32_t now, int32_t before) { return (int32_t)((uint32_t)now - (uint32_t)before); }

// Revolutions per minute of whatever shaft `countsPerRev` refers to.
inline float rpm(int32_t deltaCounts, float dtSec, float countsPerRev) {
  if (dtSec <= 0 || countsPerRev <= 0) return 0;
  return deltaCounts / countsPerRev / dtSec * 60.0f;
}

}  // namespace motor
