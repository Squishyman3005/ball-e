#include "leg_geometry.h"
#include <math.h>

namespace balance {

static constexpr float RAD = 3.14159265358979f / 180.0f;

// Pivot P, ball centre B, D = P - B. Wheel centre W = P + L*e, e = (cos a, -sin a). Contact when
// |D + L*e| = S (S = R + r):  |D|^2 + L^2 + 2L(D.e) = S^2  ->  D.e = k = (S^2 - |D|^2 - L^2) / 2L.
// D.e = Du cos a - Dz sin a = |D| cos(a + phi), phi = atan2(Dz, Du). So a = +-acos(k/|D|) - phi.
// The distance is smallest at a + phi = 180 (leg pointing at the ball's centre) and grows either side of that,
// so lowering the leg from above meets the ball at the root with a + phi in [0, 180]: a = acos(k/|D|) - phi.
LegSolution legContactAngle(const LegGeom &leg, float ballDiameterMm, float baseLiftMm) {
  LegSolution out;
  if (!leg.set() || !(ballDiameterMm > 0) || !(baseLiftMm >= 0)) return out;  // BadInput
  const float R = ballDiameterMm * 0.5f, r = leg.wheelDiameterMm * 0.5f, L = leg.legLenMm, S = R + r;
  const float du = leg.pivotUMm, dz = leg.pivotZMm + R + baseLiftMm;
  const float dLen = sqrtf(du * du + dz * dz);
  if (dLen <= R) return out;  // servo shaft inside the ball: the measurements can't be right
  const float k = (S * S - dLen * dLen - L * L) / (2.0f * L);
  if (k < -dLen) { out.status = LegSolve::BallTooSmall; return out; }
  if (k > dLen)  { out.status = LegSolve::BallTooBig;   return out; }
  const float a = acosf(k / dLen) - atan2f(dz, du);

  const float wu = du + L * cosf(a), wz = dz - L * sinf(a);  // wheel centre relative to the ball centre
  out.status = LegSolve::Ok;
  out.angleDeg = remainderf(a / RAD, 360.0f);                // (-180, 180]
  out.contactZenithDeg = atan2f(wu, wz) / RAD;
  return out;
}

const char *legSolveName(LegSolve s) {
  switch (s) {
    case LegSolve::Ok:           return "ok";
    case LegSolve::BadInput:     return "geometry not set (or servo shaft inside the ball)";
    case LegSolve::BallTooSmall: return "ball too small: the wheel can't reach it";
    case LegSolve::BallTooBig:   return "ball too big: the wheel hits it at every angle";
  }
  return "?";
}

float effortPressDeg(float wheelCmd, float start, float maxDeg, float exponent) {
  float m = fabsf(wheelCmd);
  if (!(m > start) || !(start < 1)) return 0;  // also NaN-safe
  float x = (m - start) / (1 - start);
  if (x > 1) x = 1;
  return maxDeg * powf(x, exponent);
}

float servoUsForDeg(const ServoCal &c, float deg) {
  return c.usA + (deg - c.degA) * (c.usB - c.usA) / (c.degB - c.degA);
}

float servoDegForUs(const ServoCal &c, float us) {
  return c.degA + (us - c.usA) * (c.degB - c.degA) / (c.usB - c.usA);
}

}  // namespace balance
