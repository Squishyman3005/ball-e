// Boot report for the leg targets (robot_config.h legTargets()): shared by src/robot (clasp) and leg_servo_test.
#pragma once
#include <Arduino.h>
#include "robot_config.h"

inline void printLegTargets(const LegTargets &t) {
  if (t.fromGeometry) {
    Serial.printf("Leg targets from geometry: ball %.1f mm, base lift %.1f mm, preload %.1f/%.1f/%.1f deg\n",
                  BALL_DIAMETER_MM, BASE_LIFT_MM, LEG_PRELOAD_DEG[0], LEG_PRELOAD_DEG[1], LEG_PRELOAD_DEG[2]);
    for (int i = 0; i < MOTOR_COUNT; i++)
      Serial.printf("  leg %d: contact %5.1f deg (touches ball %4.1f deg from the top)  up %5.1f deg = %4.0f us"
                    "  down %5.1f deg = %4.0f us\n",
                    i + 1, t.sol[i].angleDeg, t.sol[i].contactZenithDeg, t.upDeg[i], t.upUs[i], t.downDeg[i],
                    t.downUs[i]);
    return;
  }
  if (t.failedLeg >= 0) Serial.printf("Leg geometry not used (leg %d: %s)\n", t.failedLeg + 1, t.why);
  else                  Serial.printf("Leg geometry not used (%s)\n", t.why);
  Serial.println("  using the hand-measured LEG_UP_US / LEG_DOWN_US:");
  bool anySame = false;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    Serial.printf("  leg %d: up %4.0f us  down %4.0f us\n", i + 1, t.upUs[i], t.downUs[i]);
    anySame |= t.upUs[i] == t.downUs[i];
  }
  if (anySame) Serial.println("  NOTE: up == down for some leg: that leg won't move");
}
