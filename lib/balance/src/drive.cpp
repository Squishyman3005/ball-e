#include "drive.h"

namespace balance {

void wheelSizeScales(const float d[WHEEL_COUNT], float out[WHEEL_COUNT]) {
  float smallest = 0;
  for (int i = 0; i < WHEEL_COUNT; i++)
    if (d[i] > 0 && (smallest == 0 || d[i] < smallest)) smallest = d[i];
  for (int i = 0; i < WHEEL_COUNT; i++) out[i] = (d[i] > 0 && smallest > 0) ? smallest / d[i] : 1.0f;
}

DriveOutput wheelCommands(Vec2 balanceCmd, Vec2 userCmd, const WheelGeom geom[WHEEL_COUNT], const Budget &budget) {
  DriveOutput o;
  float peak = 0;
  for (int i = 0; i < WHEEL_COUNT; i++) {
    Wheel w;
    w.driveAngleDeg = geom[i].driveAngleDeg;
    o.mix[i] = mix(balanceCmd, userCmd, w, budget);
    o.cmd[i] = o.mix[i].total * clampf(geom[i].sizeScale, 0.0f, 1.0f);
    peak = fmaxf(peak, fabsf(o.cmd[i]));
  }
  // Desaturate: if any wheel would exceed full output, scale all of them down together. Keeps the wheels' speed
  // ratios (they must agree to move the ball) and lets a size-scaled wheel reach full output on big pushes.
  if (peak > 1.0f)
    for (int i = 0; i < WHEEL_COUNT; i++) o.cmd[i] /= peak;
  return o;
}

Vec2 ballVelocity(const float surfaceMmS[WHEEL_COUNT], const WheelGeom geom[WHEEL_COUNT]) {
  Vec2 v;
  for (int i = 0; i < WHEEL_COUNT; i++) {
    float a = geom[i].driveAngleDeg * 0.01745329252f;
    v.x += surfaceMmS[i] * sinf(a);
    v.y += surfaceMmS[i] * cosf(a);
  }
  v.x *= 2.0f / WHEEL_COUNT;
  v.y *= 2.0f / WHEEL_COUNT;
  return v;
}

Vec2 ballVelocitySlipSafe(const float s[WHEEL_COUNT], const WheelGeom geom[WHEEL_COUNT], float slipMmS) {
  if (fabsf(s[0] + s[1] + s[2]) <= slipMmS) return ballVelocity(s, geom);
  int skip = 0;
  for (int i = 1; i < WHEEL_COUNT; i++)
    if (fabsf(s[i]) > fabsf(s[skip])) skip = i;
  int j = (skip + 1) % WHEEL_COUNT, k = (skip + 2) % WHEEL_COUNT;
  // s_j = v . d_j, s_k = v . d_k, d = (sin a, cos a): solve the 2x2.
  float aj = geom[j].driveAngleDeg * 0.01745329252f, ak = geom[k].driveAngleDeg * 0.01745329252f;
  float xj = sinf(aj), yj = cosf(aj), xk = sinf(ak), yk = cosf(ak);
  float det = xj * yk - yj * xk;
  if (fabsf(det) < 1e-6f) return ballVelocity(s, geom);
  Vec2 v;
  v.x = (s[j] * yk - yj * s[k]) / det;
  v.y = (xj * s[k] - s[j] * xk) / det;
  return v;
}

}  // namespace balance
