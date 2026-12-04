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
  for (int i = 0; i < WHEEL_COUNT; i++) { g[i].driveAngleDeg = radialDriveAngle(az[i], false); g[i].sizeScale = 1; }
}

void test_radial_drive_angles() {
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, radialDriveAngle(0, false));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 120, radialDriveAngle(120, false));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 420, radialDriveAngle(240, true));  // = 60: inward from the back-left leg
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

void test_push_forward_uses_the_front_wheel_fully() {
  // Front wheel (azimuth 0) pushes forward along its leg. A pure "forward" push is all front wheel plus -0.5 of the
  // others, and a pure "right" push leaves the front wheel out.
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  Budget b;
  b.mode = Budget::Priority;
  DriveOutput o = wheelCommands({0, 0.5f}, {}, g, b);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, o.cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.25f, o.cmd[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.25f, o.cmd[2]);
  DriveOutput r = wheelCommands({0.5f, 0}, {}, g, b);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, r.cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f * 0.8660254f, r.cmd[1]);   // right leg (120 deg) pushes back-right
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.5f * 0.8660254f, r.cmd[2]);
}

void test_any_push_sums_to_zero() {
  // Three radial wheels 120 deg apart: every translation gives commands that sum to 0 (no common mode).
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  Budget b;
  for (float ang = 0; ang < 360; ang += 37) {
    Vec2 v{0.4f * sinf(ang * 0.01745329f), 0.4f * cosf(ang * 0.01745329f)};
    DriveOutput o = wheelCommands(v, {}, g, b);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0, o.cmd[0] + o.cmd[1] + o.cmd[2]);
  }
}

void test_size_scale_applies_last_and_output_is_clamped() {
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  g[0].sizeScale = 0.5f;
  Budget b;
  DriveOutput o = wheelCommands({0, 1}, {0, 1}, g, b);  // front wheel: balance 1 + stick -> clamped to 1, then x0.5
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, o.cmd[0]);
  for (int i = 0; i < WHEEL_COUNT; i++) TEST_ASSERT_TRUE(fabsf(o.cmd[i]) <= 1.0f);
}

void test_size_scaled_wheel_reaches_full_output_on_big_pushes() {
  // Front wheel scaled to 0.6 (bigger wheel). Small push: unchanged by desaturation. Big forward push: the front
  // wheel reaches full output and the rear wheels keep the same ratio to it (no motor above 1).
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  g[0].sizeScale = 0.6f;
  Budget b;
  DriveOutput small = wheelCommands({0, 0.5f}, {}, g, b);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.30f, small.cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.25f, small.cmd[1]);
  DriveOutput big = wheelCommands({0, 2.0f}, {}, g, b);  // 0.6 * 2 = 1.2 -> scaled to 1
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, big.cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f / 1.2f, big.cmd[1]);  // ratio rear/front = -1/1.2, as before scaling
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, big.cmd[1], big.cmd[2]);
  for (int i = 0; i < WHEEL_COUNT; i++) TEST_ASSERT_TRUE(fabsf(big.cmd[i]) <= 1.0f + 1e-6f);
}

void test_ball_velocity_ignores_the_slipping_wheel() {
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  const Vec2 v = {120, -80};
  float s[WHEEL_COUNT];
  for (int i = 0; i < WHEEL_COUNT; i++) {
    float a = g[i].driveAngleDeg * 0.01745329252f;
    s[i] = v.x * sinf(a) + v.y * cosf(a);
  }
  Vec2 ok = ballVelocitySlipSafe(s, g, 100);  // all gripping: the plain estimate
  TEST_ASSERT_FLOAT_WITHIN(0.5f, v.x, ok.x);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, v.y, ok.y);
  s[1] += 450;  // M2 spins 450 mm/s faster than the ball lets it: ignored
  Vec2 r = ballVelocitySlipSafe(s, g, 100);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, v.x, r.x);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, v.y, r.y);
  const float still[WHEEL_COUNT] = {0, 466, -22};  // trial 2026-12-02: ball stuck, M2 spinning
  Vec2 z = ballVelocitySlipSafe(still, g, 100);
  TEST_ASSERT_TRUE(fabsf(z.x) < 30 && fabsf(z.y) < 30);
}

void test_ball_velocity_inverts_the_wheel_projection() {
  // A ball rolling with velocity v makes each wheel's surface run at the projection of v on its drive direction
  // (the same projection the mixer uses). ballVelocity() must recover v exactly, for any direction.
  WheelGeom g[WHEEL_COUNT];
  geometry(g);
  for (float ang = 0; ang < 360; ang += 23) {
    Vec2 v{250 * sinf(ang * 0.01745329f), 250 * cosf(ang * 0.01745329f)};
    float s[WHEEL_COUNT];
    for (int i = 0; i < WHEEL_COUNT; i++) {
      float a = g[i].driveAngleDeg * 0.01745329f;
      s[i] = v.x * sinf(a) + v.y * cosf(a);
    }
    Vec2 e = ballVelocity(s, g);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, v.x, e.x);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, v.y, e.y);
  }
  // Pure forward roll seen by the wheels: front wheel +, the two rear wheels -1/2 each (radial geometry).
  const float fwd[WHEEL_COUNT] = {200, -100, -100};
  Vec2 e = ballVelocity(fwd, g);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 200, e.y);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, e.x);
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

void test_mark_stowed_records_legs_up_with_pulses_on() {
  ArmingConfig c;
  c.clasp = true;
  Arming a(c);
  TEST_ASSERT_FALSE(a.legsActive());
  a.markStowed();
  TEST_ASSERT_TRUE(a.legsActive());
  TEST_ASSERT_TRUE(a.legsUp());
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
}

void test_stow_first_start_press_requests_then_lowers() {
  ArmingConfig c;
  c.clasp = true;
  c.stowFirst = true;
  c.legSweepMs = 100;
  c.settleMs = 10;
  Arming a(c);
  ArmingInputs in;
  in.calibrated = in.safe = in.upright = true;
  a.requestToggle(in);                       // start press: a request, legs don't move yet
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  TEST_ASSERT_TRUE(a.takeStartRequest());
  TEST_ASSERT_FALSE(a.takeStartRequest());   // once
  a.markStowed();
  a.startLowering(in);                       // caller stowed + calibrated
  TEST_ASSERT_EQUAL(Arming::Lowering, a.state());
  for (uint32_t t = 0; t <= 400; t += 5) { in.nowMs = t; a.update(in); }
  TEST_ASSERT_EQUAL(Arming::Balancing, a.state());
  a.requestToggle(in);                       // press while balancing: stop, no new request
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  TEST_ASSERT_FALSE(a.takeStartRequest());
  in.upright = false;                        // not ready: refused with a reason
  a.startLowering(in);
  TEST_ASSERT_EQUAL(Arming::Disarmed, a.state());
  TEST_ASSERT_EQUAL(Arming::NotUpright, a.lastRefusal());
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
  RUN_TEST(test_wheel_size_scales);
  RUN_TEST(test_push_forward_uses_the_front_wheel_fully);
  RUN_TEST(test_any_push_sums_to_zero);
  RUN_TEST(test_size_scaled_wheel_reaches_full_output_on_big_pushes);
  RUN_TEST(test_ball_velocity_inverts_the_wheel_projection);
  RUN_TEST(test_ball_velocity_ignores_the_slipping_wheel);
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
  RUN_TEST(test_stow_first_start_press_requests_then_lowers);
  RUN_TEST(test_mark_stowed_records_legs_up_with_pulses_on);
  return UNITY_END();
}
