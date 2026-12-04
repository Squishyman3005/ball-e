// Leg clamp geometry for the robot_clasp build: from the ball's size and each leg's dimensions, the servo angle at
// which that leg's wheel meets the ball. Pure C++ (unit-tested natively in test/test_legs).
//
// Each leg moves in its own vertical plane through the robot's centre axis. In that plane:
//   origin   the point where the robot's base sits on the ball, directly above the ball's centre
//   u        horizontal, outward toward this leg          z   up
//   angle    the line servo shaft -> wheel axle, measured DOWN from horizontal-outward
//            (0 = straight out, 90 = straight down, negative = above horizontal)
// The ball's centre is then at (0, -R - baseLift): baseLift is how far the wheels hold the base up off the ball.
//
// The wheels are mounted radially: each wheel's plane is its leg's plane, which contains the ball's centre, so the wheel touches the ball
// when |wheelCentre - ballCentre| = R_ball + r_wheel. Solved in closed form: no iteration.
#pragma once

namespace balance {

struct LegGeom {
  float pivotUMm = 0;        // horizontal distance, robot centre axis -> servo output shaft
  float pivotZMm = 0;        // height of the servo shaft above the base contact point (negative = below it)
  float legLenMm = 0;        // straight-line distance, servo shaft centre -> wheel axle centre
  float wheelDiameterMm = 0;
  bool set() const { return pivotUMm > 0 && legLenMm > 0 && wheelDiameterMm > 0; }
};

enum class LegSolve {
  Ok,
  BadInput,      // a dimension is missing / non-positive, or the servo shaft would be inside the ball
  BallTooSmall,  // the wheel can't reach down to the ball at any angle
  BallTooBig,    // the wheel would be inside the ball at every angle (pivot too close to the ball)
};

struct LegSolution {
  LegSolve status = LegSolve::BadInput;
  float angleDeg = 0;          // leg angle at first contact while lowering (increasing angle)
  float contactZenithDeg = 0;  // where on the ball the wheel touches, from the top (ballbots: typically 40-60)
};

// First-contact angle for one leg. baseLiftMm >= 0 lowers the ball (relative to the body) by that much, so the
// answer is the angle that holds the base that far off the ball.
LegSolution legContactAngle(const LegGeom &leg, float ballDiameterMm, float baseLiftMm = 0);

const char *legSolveName(LegSolve s);

// Two-point servo calibration: pulse width usA at leg angle degA, usB at degB. Linear in between and beyond.
struct ServoCal {
  float usA = 0, degA = 0;
  float usB = 0, degB = 0;
  bool valid() const { return usA > 0 && usB > 0 && usA != usB && degA != degB; }
};

// Effort press: extra leg angle (deg, >= 0) while this leg's wheel drives hard. The grip a wheel needs grows with
// the force it delivers, in either direction, so its leg presses harder for as long as it pushes hard.
// Nothing up to |cmd| = start, then maxDeg * ((|cmd| - start) / (1 - start))^exponent, reaching maxDeg at 1
// (exponent 2 = quadratic; smaller = faster ramp-up at moderate commands).
float effortPressDeg(float wheelCmd, float start, float maxDeg, float exponent = 2.0f);

float servoUsForDeg(const ServoCal &c, float deg);
float servoDegForUs(const ServoCal &c, float us);

}  // namespace balance
