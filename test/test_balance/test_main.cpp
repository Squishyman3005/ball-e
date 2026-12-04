/*
  PC-side unit tests for lib/balance (pure math, no hardware).
  Run with:   pio test -e native
*/
#include <unity.h>
#include "control.h"
#include "frame.h"
#include "servo_map.h"
#include "tilt.h"

using namespace balance;

static const float DEG = 0.01745329252f;
static Vec3 gravityLeaning(float fwdDeg, float rightDeg) {
  // What a still accelerometer reads (robot frame) when leaning by these angles; small-angle-exact for one axis.
  return {-sinf(rightDeg * DEG), -sinf(fwdDeg * DEG), cosf(fwdDeg * DEG) * cosf(rightDeg * DEG)};
}

// ---- mounting ---------------------------------------------------------------

void test_mount_identity_and_validity() {
  Mount m;
  Vec3 r = m.apply({1, 2, 3});
  TEST_ASSERT_EQUAL_FLOAT(1, r.x); TEST_ASSERT_EQUAL_FLOAT(2, r.y); TEST_ASSERT_EQUAL_FLOAT(3, r.z);
  TEST_ASSERT_TRUE(m.valid());
  Mount rotated = {{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}};  // IMU turned 90 deg: sensor +X is robot forward
  TEST_ASSERT_TRUE(rotated.valid());
  Vec3 q = rotated.apply({1, 0, 0});
  TEST_ASSERT_EQUAL_FLOAT(0, q.x); TEST_ASSERT_EQUAL_FLOAT(1, q.y);
  Mount bad = {{{1, 1, 0}, {0, 0, 0}, {0, 0, 1}}};
  TEST_ASSERT_FALSE(bad.valid());
}

// ---- tilt -------------------------------------------------------------------

void test_accel_tilt_signs() {
  float f, r;
  TiltEstimator::accelTilt(gravityLeaning(0, 0), f, r);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, f); TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, r);
  TiltEstimator::accelTilt(gravityLeaning(10, 0), f, r);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10, f); TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, r);
  TiltEstimator::accelTilt(gravityLeaning(0, -20), f, r);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, f); TEST_ASSERT_FLOAT_WITHIN(0.01f, -20, r);
}

void test_tilt_initializes_from_accel() {
  TiltEstimator t;
  Tilt out = t.update(gravityLeaning(5, -3), {0, 0, 0}, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 5, out.fwd);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, -3, out.right);
}

void test_tilt_follows_gyro_fast() {
  // Lean forward at 100 deg/s for 0.1 s (nose down = -gx). The gyro should carry the estimate to ~10 deg even
  // though the accelerometer (fed the true angle) would only pull it there slowly.
  TiltEstimator t;
  t.update(gravityLeaning(0, 0), {0, 0, 0}, 0.001f);
  for (int i = 1; i <= 100; i++) t.update(gravityLeaning(i * 0.1f, 0), {-100, 0, 0}, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, t.tilt().fwd);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100, t.tilt().fwdRate);
}

void test_tilt_right_uses_positive_gy() {
  TiltEstimator t;
  t.update(gravityLeaning(0, 0), {0, 0, 0}, 0.001f);
  for (int i = 1; i <= 100; i++) t.update(gravityLeaning(0, i * 0.1f), {0, 100, 0}, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 10, t.tilt().right);
}

void test_tilt_corrects_gyro_drift() {
  // Robot still and level, but the gyro has a 2 deg/s uncorrected bias. Pure integration would drift 20 deg in
  // 10 s; the accelerometer pull keeps the error at about bias * tau = 1 deg.
  TiltEstimator t(0.5f);
  for (int i = 0; i < 10000; i++) t.update(gravityLeaning(0, 0), {-2, 0, 0}, 0.001f);
  TEST_ASSERT_FLOAT_WITHIN(1.2f, 0, t.tilt().fwd);
}

void test_tilt_ignores_accel_during_shove() {
  // 1.5 g reading (robot being shoved) must not yank the estimate toward the bogus accel angle.
  TiltEstimator t;
  t.update(gravityLeaning(0, 0), {0, 0, 0}, 0.001f);
  for (int i = 0; i < 200; i++) t.update({0, -1.0f, 1.1f}, {0, 0, 0}, 0.001f);  // |a| ~1.49 g, "42 deg"
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, t.tilt().fwd);
}

void test_gyro_bias_estimator() {
  GyroBiasEstimator b(100, 0.5f);
  for (int i = 0; i < 100; i++) b.add({-1.8f + 0.1f * ((i % 3) - 1), -0.7f, -0.5f});
  TEST_ASSERT_TRUE(b.done());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -1.8f, b.bias().x);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.7f, b.bias().y);
}

void test_gyro_bias_restarts_if_moved() {
  GyroBiasEstimator b(100, 0.5f);
  for (int i = 0; i < 100; i++) b.add({(i % 2) ? 20.0f : -20.0f, 0, 0});  // being waved around
  TEST_ASSERT_FALSE(b.done());
  TEST_ASSERT_EQUAL_INT(1, b.restarts());
  for (int i = 0; i < 100; i++) b.add({0.3f, 0, 0});
  TEST_ASSERT_TRUE(b.done());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.3f, b.bias().x);
}

// ---- balance controller -----------------------------------------------------

void test_balance_drives_toward_lean() {
  BalanceGains g;  // kp = 1/15 per deg, 1 deg deadband
  Tilt t; t.fwd = 8;
  Vec2 c = balanceCommand(t, g);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.0f / 15, c.y);  // (8 - 1 deg deadband) / 15
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0, c.x);
  t = {}; t.right = -4;
  c = balanceCommand(t, g);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -3.0f / 15, c.x);
}

void test_balance_deadband_and_saturation() {
  BalanceGains g;
  Tilt t; t.fwd = 0.8f;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, balanceCommand(t, g).y);
  t.fwd = 40; t.right = 40;  // pushes may exceed 1 (the per-wheel output limit is applied after mixing)
  TEST_ASSERT_FLOAT_WITHIN(0.001f, BALANCE_PUSH_LIMIT, length(balanceCommand(t, g)));
}

void test_balance_velocity_term_adds_with_kp_sign() {
  // Ball drifting forward at 300 mm/s, robot upright: kv pushes FURTHER forward (same sign as kp), so the robot
  // leans back and then brakes the drift. kv = 0 leaves the PD law unchanged.
  BalanceGains g;
  Tilt t;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0, balanceCommand(t, g, {0, 300}).y);
  g.kv = 0.001f;
  Vec2 c = balanceCommand(t, g, {-100, 300});
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, c.y);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.1f, c.x);
  TEST_ASSERT_TRUE(length(balanceCommand(t, g, {0, 5000})) <= BALANCE_PUSH_LIMIT + 1e-6f);  // still clamped
}

void test_balance_progressive_kp() {
  // kpBoostDeg 8: at 8 deg of lean the lean term doubles; near upright it barely changes; 0 = plain kp.
  BalanceGains g;
  g.kp = 0.1f; g.deadbandDeg = 0;
  Tilt t; t.fwd = 8;
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.8f, balanceCommand(t, g).y);   // 0.1 * 8
  g.kpBoostDeg = 8;
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.6f, balanceCommand(t, g).y);   // 0.1 * 2 * 8
  t.fwd = 1;
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1f * 1.125f, balanceCommand(t, g).y);
  t = {}; t.fwd = 3; t.right = 4;  // 5 deg total: x1.625 on both axes
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1f * 1.625f * 4, balanceCommand(t, g).x);
}

// ---- mixer ------------------------------------------------------------------

void test_front_wheel_follows_joystick_direction() {
  Wheel front{0};
  Budget b; b.mode = Budget::Fixed; b.balanceMax = 0.7f; b.userMax = 0.3f;
  Vec2 none;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, mix(none, {0, 1}, front, b).total);              // forward
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.3f, mix(none, {0, -1}, front, b).total);            // backward
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f * 0.70711f, mix(none, {0.70711f, 0.70711f}, front, b).total);  // diagonal
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, mix(none, {1, 0}, front, b).total);              // fully sideways
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, mix(none, {-1, 0}, front, b).total);
}

void test_three_wheels_share_the_work() {
  // Three wheels 120 deg apart: each wheel's share is the projection onto its own drive direction.
  Wheel w0{0}, w1{120}, w2{240};
  Budget b; b.mode = Budget::Fixed; b.userMax = 1.0f; b.balanceMax = 1.0f;
  Vec2 fwd = {0, 1};
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, mix({}, fwd, w0, b).total);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, mix({}, fwd, w1, b).total);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, mix({}, fwd, w2, b).total);
}

void test_fixed_budget_caps_each_share() {
  Wheel front{0};
  Budget b; b.mode = Budget::Fixed; b.balanceMax = 0.7f; b.userMax = 0.3f;
  WheelOutput o = mix({0, 1}, {0, 1}, front, b);  // balance asks for 1.0, user pushes full forward
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.7f, o.balance);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, o.user);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, o.total);
}

void test_priority_budget_balance_wins() {
  Wheel front{0};
  Budget b; b.mode = Budget::Priority; b.userMax = 0.3f;
  WheelOutput o = mix({0, 0.9f}, {0, 1}, front, b);   // balance needs 0.9: user gets only the 0.1 left
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.9f, o.balance);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, o.user);
  o = mix({0, 1.0f}, {0, 1}, front, b);                // balance saturated: user gets nothing
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, o.user);
  o = mix({0, 0.2f}, {0, -1}, front, b);               // plenty of headroom: user gets full 0.3
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.3f, o.user);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.1f, o.total);
}

void test_oversized_joystick_is_clamped() {
  Wheel front{0};
  Budget b; b.mode = Budget::Fixed; b.userMax = 0.3f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, mix({}, {0, 1.4f}, front, b).user);  // square-ish stick corners > 1
}

// ---- supervisor -------------------------------------------------------------

void test_supervisor_needs_imu_first() {
  Supervisor s;
  s.update(100, Tilt{});
  TEST_ASSERT_FALSE(s.motorsEnabled());
  TEST_ASSERT_EQUAL_INT(Supervisor::NoImuYet, s.reason());
  s.imuSample(100);
  s.update(101, Tilt{});
  TEST_ASSERT_TRUE(s.motorsEnabled());
}

void test_supervisor_joystick_timeout() {
  Supervisor s;
  s.imuSample(1000); s.joystickPacket(1000);
  s.update(1000, Tilt{});
  TEST_ASSERT_TRUE(s.userEnabled());
  s.imuSample(1250);
  s.update(1250, Tilt{});  // 250 ms since last packet
  TEST_ASSERT_TRUE(s.motorsEnabled());
  TEST_ASSERT_FALSE(s.userEnabled());
}

void test_supervisor_imu_timeout() {
  Supervisor s;
  s.imuSample(1000);
  s.update(1030, Tilt{});
  TEST_ASSERT_FALSE(s.motorsEnabled());
  TEST_ASSERT_EQUAL_INT(Supervisor::ImuTimeout, s.reason());
}

void test_supervisor_tilt_latch() {
  Supervisor s;
  Tilt t;
  s.imuSample(10); t.fwd = 35; s.update(10, t);
  TEST_ASSERT_EQUAL_INT(Supervisor::TiltLimit, s.reason());
  s.imuSample(20); t.fwd = 10; s.update(20, t);   // back under 30 but not level: stays off
  TEST_ASSERT_FALSE(s.motorsEnabled());
  s.imuSample(30); t.fwd = 3; s.update(30, t);    // within 5 deg: re-armed
  TEST_ASSERT_TRUE(s.motorsEnabled());
}

void test_supervisor_millis_wraparound() {
  Supervisor s;
  s.imuSample(0xFFFFFFF0u); s.joystickPacket(0xFFFFFFF0u);
  s.update(5, Tilt{});  // 21 ms later, across the 32-bit wrap
  TEST_ASSERT_FALSE(s.motorsEnabled());  // 21 ms > 20 ms IMU timeout
  s.imuSample(5);
  s.update(6, Tilt{});
  TEST_ASSERT_TRUE(s.userEnabled());     // joystick 22 ms old: still fresh
}

// ---- servo mapping ----------------------------------------------------------

void test_servo_map() {
  ServoMap m;  // stop 1500, deadband 30, span 500
  TEST_ASSERT_EQUAL_FLOAT(1500, m.pulseUs(0));
  TEST_ASSERT_EQUAL_FLOAT(1500, m.pulseUs(0.01f));          // below minCmd: exact stop
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1530, m.pulseUs(0.02f));  // jumps straight past the deadband
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2000, m.pulseUs(1));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000, m.pulseUs(-1));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2000, m.pulseUs(5));      // clamped
  m.reverse = true;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1000, m.pulseUs(1));
}

void test_servo_map_position_servo() {
  // Standard 180 servo used as a gauge: linear, centered, +-333 us (~60 deg), no dead zone.
  ServoMap m;
  m.stopUs = 1500; m.deadbandUs = 0; m.spanUs = 333; m.minCmd = 0;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1500, m.pulseUs(0));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1500 + 3.33f, m.pulseUs(0.01f));  // tiny commands still show
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1500 + 166.5f, m.pulseUs(0.5f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1833, m.pulseUs(1));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1167, m.pulseUs(-1));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1833, m.pulseUs(3));               // never past the safe swing
}

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_mount_identity_and_validity);
  RUN_TEST(test_accel_tilt_signs);
  RUN_TEST(test_tilt_initializes_from_accel);
  RUN_TEST(test_tilt_follows_gyro_fast);
  RUN_TEST(test_tilt_right_uses_positive_gy);
  RUN_TEST(test_tilt_corrects_gyro_drift);
  RUN_TEST(test_tilt_ignores_accel_during_shove);
  RUN_TEST(test_gyro_bias_estimator);
  RUN_TEST(test_gyro_bias_restarts_if_moved);
  RUN_TEST(test_balance_drives_toward_lean);
  RUN_TEST(test_balance_velocity_term_adds_with_kp_sign);
  RUN_TEST(test_balance_progressive_kp);
  RUN_TEST(test_balance_deadband_and_saturation);
  RUN_TEST(test_front_wheel_follows_joystick_direction);
  RUN_TEST(test_three_wheels_share_the_work);
  RUN_TEST(test_fixed_budget_caps_each_share);
  RUN_TEST(test_priority_budget_balance_wins);
  RUN_TEST(test_oversized_joystick_is_clamped);
  RUN_TEST(test_supervisor_needs_imu_first);
  RUN_TEST(test_supervisor_joystick_timeout);
  RUN_TEST(test_supervisor_imu_timeout);
  RUN_TEST(test_supervisor_tilt_latch);
  RUN_TEST(test_supervisor_millis_wraparound);
  RUN_TEST(test_servo_map);
  RUN_TEST(test_servo_map_position_servo);
  return UNITY_END();
}
