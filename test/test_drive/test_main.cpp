/*
  PC-side unit tests for the robot's wheel mixing (lib/balance/drive.h) and arming state machine (arming.h).
  Run with:   pio test -e native
*/
#include <unity.h>
#include "arming.h"
#include "drive.h"

using namespace balance;

void setUp() {}
void tearDown() {}

// ---- drive ------------------------------------------------------------------

static void geometry(WheelGeom g[WHEEL_COUNT]) {
  const float az[WHEEL_COUNT] = {0, 120, 240};
  for (int i = 0; i < WHEEL_COUNT; i++) { g[i].driveAngleDeg = tangentialDriveAngle(az[i], false); g[i].sizeScale = 1; }
}

void test_radial_drive_angles() {
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, radialDriveAngle(0, false));      // front wheel pushes forward
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 120, radialDriveAngle(120, false));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 420, radialDriveAngle(240, true));   // inward = 180 deg round
  // Radial wheels at 120 deg: a forward push is carried fully by the front wheel, the back two pull half each.
  Wheel w0{radialDriveAngle(0, false)}, w1{radialDriveAngle(120, false)}, w2{radialDriveAngle(240, false)};
  Vec2 fwd{0, 1};
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, project(fwd, w0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, project(fwd, w1));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f, project(fwd, w2));
}

void test_tangential_drive_angles() {
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 90, tangentialDriveAngle(0, false));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 210, tangentialDriveAngle(120, false));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 150, tangentialDriveAngle(240, true));
}

void test_wheel_size_scales() {
  const float d[WHEEL_COUNT] = {82, 48, 48};
  float s[WHEEL_COUNT];
  wheelSizeScales(d, s);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 48.0f / 82.0f, s[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, s[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, s[2]);
  const float bad[WHEEL_COUNT] = {0, 48, -1};
  wheelSizeScales(bad, s);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, s[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1, s[2]);
}

void test_push_right_uses_the_front_wheel_fully() {
  // Front wheel (azimuth 0) pushes at 90 deg = right. A pure "right" push is all front wheel plus -0.5 of the others.
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  Budget b;
  b.mode = Budget::Priority;
  DriveOutput o = wheelCommands({0.5f, 0}, {}, 0, g, b);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, o.cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.25f, o.cmd[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.25f, o.cmd[2]);
}

void test_any_push_sums_to_zero_and_yaw_adds_equally() {
  // Three wheels 120 deg apart: a translation never spins the robot (commands sum to 0); yaw is common-mode.
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  Budget b;
  for (float ang = 0; ang < 360; ang += 37) {
    Vec2 v{0.4f * sinf(ang * 0.01745329f), 0.4f * cosf(ang * 0.01745329f)};
    DriveOutput o = wheelCommands(v, {}, 0, g, b);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, o.cmd[0] + o.cmd[1] + o.cmd[2]);
    DriveOutput y = wheelCommands(v, {}, 0.1f, g, b);
    for (int i = 0; i < WHEEL_COUNT; i++) TEST_ASSERT_FLOAT_WITHIN(1e-4f, o.cmd[i] + 0.1f, y.cmd[i]);
  }
}

void test_size_scale_applies_last_and_output_is_clamped() {
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  g[0].sizeScale = 0.5f;
  Budget b;
  DriveOutput o = wheelCommands({1, 0}, {}, 1, g, b);  // front wheel: 1 + 1 -> clamped to 1, then x0.5
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, o.cmd[0]);
  for (int i = 0; i < WHEEL_COUNT; i++) TEST_ASSERT_TRUE(fabsf(o.cmd[i]) <= 1.0f);
}

// ---- arming -----------------------------------------------------------------

static ArmingInputs readyAt(uint32_t t) {
  ArmingInputs in;
  in.nowMs = t;
  in.calibrated = in.safe = in.upright = true;
  return in;
}

// Press and release the button between t0 and t1 (feeds update() every 10 ms).
// Loops count steps rather than compare times, so they also work across the millis() wrap.
static void press(Arming &a, ArmingInputs base, uint32_t t0, uint32_t t1) {
  for (uint32_t k = 0, n = (t1 - t0) / 10; k <= n; k++) { base.nowMs = t0 + 10 * k; base.button = true; a.update(base); }
  base.nowMs = t1 + 10;
  base.button = false;
  a.update(base);
}

static void runUntil(Arming &a, ArmingInputs base, uint32_t t0, uint32_t t1) {
  for (uint32_t k = 0, n = (t1 - t0) / 10; k <= n; k++) { base.nowMs = t0 + 10 * k; a.update(base); }
}

void test_arming_short_press_toggles_balancing() {
  Arming a;
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  press(a, readyAt(0), 0, 100);
  TEST_ASSERT_TRUE(a.motorsOn());
  // A press stops it on the press edge itself, before release.
  ArmingInputs in = readyAt(500);
  in.button = true;
  a.update(in);
  TEST_ASSERT_FALSE(a.motorsOn());
  in.button = false;
  in.nowMs = 600;
  a.update(in);
  TEST_ASSERT_FALSE(a.motorsOn());  // the release of a stopping press must not re-arm
}

void test_arming_refuses_when_not_ready() {
  Arming a;
  ArmingInputs in = readyAt(0);
  in.upright = false;
  press(a, in, 0, 100);
  TEST_ASSERT_FALSE(a.motorsOn());
  TEST_ASSERT_EQUAL(Arming::NotUpright, a.lastRefusal());
  in = readyAt(200);
  in.calibrated = false;
  press(a, in, 200, 300);
  TEST_ASSERT_EQUAL(Arming::NotCalibrated, a.lastRefusal());
  in = readyAt(400);
  in.safe = false;
  press(a, in, 400, 500);
  TEST_ASSERT_EQUAL(Arming::NotSafe, a.lastRefusal());
  TEST_ASSERT_FALSE(a.motorsOn());
}

void test_arming_fall_disarms_and_stale_joystick_does_not() {
  Arming a;
  press(a, readyAt(0), 0, 100);
  TEST_ASSERT_TRUE(a.motorsOn());
  ArmingInputs in = readyAt(200);
  in.upright = false;  // leaning while balancing is normal: only the supervisor (fall/IMU) decides
  runUntil(a, in, 200, 5000);  // no button input at all for seconds (joystick stale) -> keeps balancing
  TEST_ASSERT_TRUE(a.motorsOn());
  in.safe = false;
  in.nowMs = 5010;
  a.update(in);
  TEST_ASSERT_FALSE(a.motorsOn());
}

void test_arming_long_press_does_nothing_without_legs() {
  Arming a;
  press(a, readyAt(0), 0, 1500);
  TEST_ASSERT_FALSE(a.motorsOn());  // long press is not a short press
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
}

static ArmingConfig claspCfg() {
  ArmingConfig c;
  c.clasp = true;
  c.legSweepMs = 1000;
  c.settleMs = 300;
  c.longPressMs = 1000;
  return c;
}

void test_clasp_lowers_one_leg_at_a_time_then_balances() {
  Arming a(claspCfg());
  TEST_ASSERT_FALSE(a.legsActive());
  press(a, readyAt(0), 0, 100);  // release at 110 starts lowering
  TEST_ASSERT_EQUAL(Arming::Lowering, a.state());
  TEST_ASSERT_TRUE(a.legsActive());
  ArmingInputs in = readyAt(0);
  for (uint32_t t = 120; t < 3200; t += 10) {  // 3 legs x 1000 ms from the release at 110
    in.nowMs = t;
    a.update(in);
    int moving = 0;
    for (int i = 0; i < Arming::LEGS; i++) {
      float p = a.legPosition(i);
      if (p > 0 && p < 1) moving++;
      if (i > 0 && p > 0) TEST_ASSERT_EQUAL_FLOAT(1.0f, a.legPosition(i - 1));  // strictly in order 0, 1, 2
    }
    TEST_ASSERT_TRUE(moving <= 1);
    TEST_ASSERT_FALSE(a.motorsOn());  // motors stay off while legs move
  }
  TEST_ASSERT_TRUE(a.legsDown());
  TEST_ASSERT_EQUAL(Arming::Settling, a.state());
  runUntil(a, readyAt(0), 3200, 3600);
  TEST_ASSERT_TRUE(a.motorsOn());
}

void test_clasp_disarm_keeps_legs_down_and_long_press_raises_in_reverse() {
  Arming a(claspCfg());
  press(a, readyAt(0), 0, 100);
  runUntil(a, readyAt(0), 120, 3600);
  TEST_ASSERT_TRUE(a.motorsOn());
  press(a, readyAt(0), 4000, 4050);  // stop
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  TEST_ASSERT_TRUE(a.legsDown());
  press(a, readyAt(0), 5000, 5050);  // short press with legs already down: straight to balancing
  TEST_ASSERT_TRUE(a.motorsOn());
  press(a, readyAt(0), 6000, 6050);  // stop again
  // Long press: hold 1.2 s -> raising starts while held
  ArmingInputs in = readyAt(0);
  in.button = true;
  for (uint32_t t = 7000; t <= 8200; t += 10) { in.nowMs = t; a.update(in); }
  TEST_ASSERT_EQUAL(Arming::Raising, a.state());
  in.button = false;
  for (uint32_t t = 8210; t < 12000; t += 10) {
    in.nowMs = t;
    a.update(in);
    int moving = 0;
    for (int i = 0; i < Arming::LEGS; i++) {
      float p = a.legPosition(i);
      if (p > 0 && p < 1) moving++;
      if (i < Arming::LEGS - 1 && p < 1) TEST_ASSERT_EQUAL_FLOAT(0.0f, a.legPosition(i + 1));  // order 2, 1, 0
    }
    TEST_ASSERT_TRUE(moving <= 1);
    TEST_ASSERT_FALSE(a.motorsOn());
  }
  TEST_ASSERT_TRUE(a.legsUp());
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
}

void test_clasp_fall_during_lowering_aborts_and_holds_legs() {
  Arming a(claspCfg());
  press(a, readyAt(0), 0, 100);
  runUntil(a, readyAt(0), 120, 600);
  float held = a.legPosition(0);
  TEST_ASSERT_TRUE(held > 0 && held < 1);
  ArmingInputs in = readyAt(610);
  in.safe = false;
  a.update(in);
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  runUntil(a, readyAt(0), 620, 2000);
  TEST_ASSERT_EQUAL_FLOAT(held, a.legPosition(0));
}

void test_serial_lower_does_not_arm() {
  Arming a(claspCfg());
  a.requestLower(readyAt(0));
  runUntil(a, readyAt(0), 10, 3500);
  TEST_ASSERT_TRUE(a.legsDown());
  TEST_ASSERT_FALSE(a.motorsOn());
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  Arming fixed;
  fixed.requestLower(readyAt(0));
  TEST_ASSERT_EQUAL(Arming::LegsNotFitted, fixed.lastRefusal());
}

void test_arming_millis_wraparound() {
  Arming a(claspCfg());
  uint32_t t0 = 0xFFFFFF00u;
  press(a, readyAt(0), t0, t0 + 50);
  runUntil(a, readyAt(0), t0 + 60, t0 + 3600);  // crosses 2^32
  TEST_ASSERT_TRUE(a.motorsOn());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_radial_drive_angles);
  RUN_TEST(test_tangential_drive_angles);
  RUN_TEST(test_wheel_size_scales);
  RUN_TEST(test_push_right_uses_the_front_wheel_fully);
  RUN_TEST(test_any_push_sums_to_zero_and_yaw_adds_equally);
  RUN_TEST(test_size_scale_applies_last_and_output_is_clamped);
  RUN_TEST(test_arming_short_press_toggles_balancing);
  RUN_TEST(test_arming_refuses_when_not_ready);
  RUN_TEST(test_arming_fall_disarms_and_stale_joystick_does_not);
  RUN_TEST(test_arming_long_press_does_nothing_without_legs);
  RUN_TEST(test_clasp_lowers_one_leg_at_a_time_then_balances);
  RUN_TEST(test_clasp_disarm_keeps_legs_down_and_long_press_raises_in_reverse);
  RUN_TEST(test_clasp_fall_during_lowering_aborts_and_holds_legs);
  RUN_TEST(test_serial_lower_does_not_arm);
  RUN_TEST(test_arming_millis_wraparound);
  return UNITY_END();
}
