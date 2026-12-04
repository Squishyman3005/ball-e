/*
  PC-side unit tests for lib/motor (DRV8871 mapping + encoder math).  pio test -e native
*/
#include <unity.h>
#include "drv8871.h"
#include "encoder_math.h"

using namespace motor;

void setUp() {}
void tearDown() {}

static void assertDuty(float in1, float in2, BridgeDuty d) {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, in1, d.in1);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, in2, d.in2);
}

void test_fast_decay() {
  assertDuty(0.4f, 0, bridge(0.4f, Decay::Fast));   // forward: IN1 PWM, IN2 low
  assertDuty(0, 0.4f, bridge(-0.4f, Decay::Fast));  // reverse: IN2 PWM
  assertDuty(0, 0, bridge(0, Decay::Fast));         // zero = coast
  assertDuty(1, 0, bridge(1, Decay::Fast));
}

void test_slow_decay() {
  assertDuty(1, 0.6f, bridge(0.4f, Decay::Slow));   // forward 40%: IN1 high, IN2 high (brake) 60% of the time
  assertDuty(0.6f, 1, bridge(-0.4f, Decay::Slow));
  assertDuty(1, 1, bridge(0, Decay::Slow));         // zero = brake
  assertDuty(1, 0, bridge(1, Decay::Slow));         // full forward = plain IN1=1, IN2=0
  assertDuty(0, 1, bridge(-1, Decay::Slow));
}

void test_bridge_clamps_reverses_and_rejects_nan() {
  assertDuty(1, 0, bridge(3, Decay::Fast));
  assertDuty(0, 1, bridge(-3, Decay::Fast));
  assertDuty(0, 0.5f, bridge(0.5f, Decay::Fast, true));
  assertDuty(0, 0, bridge(NAN, Decay::Fast));
}

void test_slew() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, slew(0, 1, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.1f, slew(0, -1, 0.1f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.55f, slew(0.5f, 0.55f, 0.1f));  // close enough: lands exactly
}

void test_deadband_comp() {
  TEST_ASSERT_EQUAL_FLOAT(0, deadbandComp(0, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.28f, deadbandComp(0.1f, 0.2f));
  // Below the ramp threshold (0.05) the output ramps from 0: continuous, no jump to +-minCmd.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.24f, deadbandComp(0.05f, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.24f, deadbandComp(0.0499999f, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.048f, deadbandComp(0.01f, 0.2f));
  // Regression: jitter around zero (+0.01 / -0.01) used to become +-minCmd and shake the motor in place.
  TEST_ASSERT_TRUE(fabsf(deadbandComp(0.01f, 0.25f) - deadbandComp(-0.01f, 0.25f)) < 0.12f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.6f, deadbandComp(-0.5f, 0.2f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, deadbandComp(3, 0.2f));    // clamped
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1f, deadbandComp(0.1f, 0));    // minCmd 0 = unchanged
  TEST_ASSERT_EQUAL_FLOAT(0, deadbandComp(NAN, 0.2f));
}

void test_encoder_math() {
  TEST_ASSERT_EQUAL_INT(44, countsPerMotorRev(11));
  TEST_ASSERT_EQUAL_INT32(10, countDelta(5, -5));
  TEST_ASSERT_EQUAL_INT32(2, countDelta(INT32_MIN, INT32_MAX - 1));  // wraps cleanly
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6000, rpm(880, 0.2f, 44));        // 880 counts in 0.2 s = 100 rev/s
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -6000, rpm(-880, 0.2f, 44));
  TEST_ASSERT_EQUAL_FLOAT(0, rpm(100, 0, 44));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_fast_decay);
  RUN_TEST(test_slow_decay);
  RUN_TEST(test_bridge_clamps_reverses_and_rejects_nan);
  RUN_TEST(test_slew);
  RUN_TEST(test_deadband_comp);
  RUN_TEST(test_encoder_math);
  return UNITY_END();
}
