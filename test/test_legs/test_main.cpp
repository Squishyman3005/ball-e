// Native tests for the leg clamp geometry (lib/balance/src/leg_geometry.h): pio test -e native -f test_legs
#include <math.h>
#include <initializer_list>
#include <unity.h>
#include "leg_geometry.h"

using namespace balance;

void setUp() {}
void tearDown() {}

static constexpr float RAD = 3.14159265358979f / 180.0f;

// Hand-solved case: shaft at (100, 0), 50 mm leg, 50 mm wheel. Leg straight down puts the wheel centre at
// (100, -50); that touches a ball of radius R when 100^2 + (R - 50)^2 = (R + 25)^2, i.e. R = 11875 / 150.
static LegGeom handLeg() {
  LegGeom g;
  g.pivotUMm = 100;
  g.pivotZMm = 0;
  g.legLenMm = 50;
  g.wheelDiameterMm = 50;
  return g;
}
static constexpr float HAND_BALL_D = 2.0f * 11875.0f / 150.0f;

// Distance wheel centre -> ball centre at leg angle deg, minus the touching distance (0 = just touching).
static float gapMm(const LegGeom &g, float ballD, float lift, float deg) {
  float R = ballD / 2, a = deg * RAD;
  float wu = g.pivotUMm + g.legLenMm * cosf(a), wz = g.pivotZMm - g.legLenMm * sinf(a);
  float bz = -R - lift;
  return sqrtf(wu * wu + (wz - bz) * (wz - bz)) - (R + g.wheelDiameterMm / 2);
}

void test_hand_solved_case_is_straight_down() {
  LegSolution s = legContactAngle(handLeg(), HAND_BALL_D);
  TEST_ASSERT_EQUAL(LegSolve::Ok, s.status);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 90.0f, s.angleDeg);
  // wheel centre relative to ball centre: (100, 50 - 50 + R - 50) -> zenith atan2(100, R - 50)
  TEST_ASSERT_FLOAT_WITHIN(0.01f, atan2f(100.0f, HAND_BALL_D / 2 - 50.0f) / RAD, s.contactZenithDeg);
}

// Typical robot-ish numbers: the answer must actually touch, and be the FIRST touch while lowering.
void test_solution_touches_and_is_first_contact() {
  LegGeom g;
  g.pivotUMm = 90;
  g.pivotZMm = 20;
  g.legLenMm = 80;
  g.wheelDiameterMm = 48;
  for (float ballD : {180.0f, 220.0f, 260.0f}) {
    for (float lift : {0.0f, 3.0f}) {
      LegSolution s = legContactAngle(g, ballD, lift);
      TEST_ASSERT_EQUAL(LegSolve::Ok, s.status);
      TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, gapMm(g, ballD, lift, s.angleDeg));
      TEST_ASSERT_TRUE(gapMm(g, ballD, lift, s.angleDeg - 1.0f) > 0);  // a degree higher: still clear
      TEST_ASSERT_TRUE(gapMm(g, ballD, lift, s.angleDeg + 1.0f) < 0);  // a degree lower: pressing in
    }
  }
}

void test_lifting_the_base_needs_the_legs_further_down() {
  LegGeom g = handLeg();
  float a0 = legContactAngle(g, HAND_BALL_D, 0).angleDeg;
  float a3 = legContactAngle(g, HAND_BALL_D, 3).angleDeg;
  TEST_ASSERT_TRUE(a3 > a0);
}

void test_bigger_wheel_touches_sooner() {
  LegGeom small = handLeg(), big = handLeg();
  small.wheelDiameterMm = 48;
  big.wheelDiameterMm = 82;
  LegSolution s = legContactAngle(small, HAND_BALL_D), b = legContactAngle(big, HAND_BALL_D);
  TEST_ASSERT_EQUAL(LegSolve::Ok, s.status);
  TEST_ASSERT_EQUAL(LegSolve::Ok, b.status);
  TEST_ASSERT_TRUE(b.angleDeg < s.angleDeg);
}

void test_unreachable_and_bad_inputs() {
  LegGeom g = handLeg();
  g.pivotUMm = 400;  // far out: a 50 mm leg can't reach a small ball
  TEST_ASSERT_EQUAL(LegSolve::BallTooSmall, legContactAngle(g, 100).status);

  g = handLeg();
  g.pivotUMm = 60;  // shaft just outside a 100 mm-radius ball, short 10 mm leg: the 25 mm-radius wheel is
  g.pivotZMm = -10;  // always inside it
  g.legLenMm = 10;
  TEST_ASSERT_EQUAL(LegSolve::BallTooBig, legContactAngle(g, 200).status);

  TEST_ASSERT_EQUAL(LegSolve::BadInput, legContactAngle(LegGeom{}, 200).status);  // nothing measured yet
  TEST_ASSERT_EQUAL(LegSolve::BadInput, legContactAngle(handLeg(), 0).status);
  TEST_ASSERT_EQUAL(LegSolve::BadInput, legContactAngle(handLeg(), 200, -1).status);
  g = handLeg();
  g.pivotUMm = 10;  // shaft inside a 200 mm ball
  g.pivotZMm = -20;
  TEST_ASSERT_EQUAL(LegSolve::BadInput, legContactAngle(g, 200).status);
}

void test_servo_calibration_two_points() {
  ServoCal c;
  c.usA = 1000; c.degA = 0;   // leg horizontal
  c.usB = 1900; c.degB = 90;  // leg straight down
  TEST_ASSERT_TRUE(c.valid());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1450.0f, servoUsForDeg(c, 45));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 900.0f, servoUsForDeg(c, -10));  // extrapolates
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f, servoDegForUs(c, 1450));

  ServoCal mirrored;  // servo on the other side: angle down = shorter pulse
  mirrored.usA = 2000; mirrored.degA = 0;
  mirrored.usB = 1100; mirrored.degB = 90;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1550.0f, servoUsForDeg(mirrored, 45));

  TEST_ASSERT_FALSE(ServoCal{}.valid());
  ServoCal same = c;
  same.usB = same.usA;
  TEST_ASSERT_FALSE(same.valid());
}

void test_effort_press_quadratic_in_either_direction() {
  // start 0.3, max 5: nothing up to 0.3, then 5 * ((|c| - 0.3) / 0.7)^2, the same for backward commands.
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, effortPressDeg(0.3f, 0.3f, 5));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5 * (0.2f / 0.7f) * (0.2f / 0.7f), effortPressDeg(0.5f, 0.3f, 5));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5 * (0.5f / 0.7f) * (0.5f / 0.7f), effortPressDeg(-0.8f, 0.3f, 5));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5, effortPressDeg(1.0f, 0.3f, 5));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5, effortPressDeg(-1.7f, 0.3f, 5));  // capped
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, effortPressDeg(NAN, 0.3f, 5));
  // exponent 1.5 ramps up faster at moderate commands, same endpoints
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5 * powf(0.5f / 0.7f, 1.5f), effortPressDeg(0.8f, 0.3f, 5, 1.5f));
  TEST_ASSERT_TRUE(effortPressDeg(0.6f, 0.3f, 5, 1.5f) > effortPressDeg(0.6f, 0.3f, 5));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5, effortPressDeg(1.0f, 0.3f, 5, 1.5f));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_hand_solved_case_is_straight_down);
  RUN_TEST(test_solution_touches_and_is_first_contact);
  RUN_TEST(test_lifting_the_base_needs_the_legs_further_down);
  RUN_TEST(test_bigger_wheel_touches_sooner);
  RUN_TEST(test_unreachable_and_bad_inputs);
  RUN_TEST(test_servo_calibration_two_points);
  RUN_TEST(test_effort_press_quadratic_in_either_direction);
  return UNITY_END();
}
