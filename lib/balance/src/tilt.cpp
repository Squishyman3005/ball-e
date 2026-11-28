#include "tilt.h"

namespace balance {

static constexpr float RAD_TO_DEG_F = 57.29577951f;

void GyroBiasEstimator::add(Vec3 g) {
  if (done_) return;
  float v[3] = {g.x, g.y, g.z};
  for (int k = 0; k < 3; k++) { sum_[k] += v[k]; sumSq_[k] += (double)v[k] * v[k]; }
  if (++count_ < n_) return;

  double mean[3];
  bool still = true;
  for (int k = 0; k < 3; k++) {
    mean[k] = sum_[k] / count_;
    double var = sumSq_[k] / count_ - mean[k] * mean[k];
    if (var > (double)maxStd_ * maxStd_) still = false;
  }
  if (still) {
    bias_ = {(float)mean[0], (float)mean[1], (float)mean[2]};
    done_ = true;
  } else {
    restarts_++;
  }
  count_ = 0;
  for (int k = 0; k < 3; k++) sum_[k] = sumSq_[k] = 0;
}

void TiltEstimator::accelTilt(Vec3 a, float &fwdDeg, float &rightDeg) {
  // Leaning forward by t tips the +Y axis down, so the measured "up" (reaction to gravity) gets a -sin(t)
  // component on Y; same for leaning right and X.
  fwdDeg   = atan2f(-a.y, a.z) * RAD_TO_DEG_F;
  rightDeg = atan2f(-a.x, a.z) * RAD_TO_DEG_F;
}

const Tilt &TiltEstimator::update(Vec3 a, Vec3 g, float dt) {
  // Right-hand rule (X right, Y forward, Z up): a positive X rotation lifts the nose, so leaning forward is -gx;
  // a positive Y rotation tips the top toward +X, so leaning right is +gy.
  tilt_.fwdRate   = -g.x;
  tilt_.rightRate = g.y;

  float accFwd, accRight;
  accelTilt(a, accFwd, accRight);

  if (!init_) {
    tilt_.fwd = accFwd;
    tilt_.right = accRight;
    init_ = true;
    return tilt_;
  }

  float fwd   = tilt_.fwd + tilt_.fwdRate * dt;
  float right = tilt_.right + tilt_.rightRate * dt;

  float mag = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
  if (fabsf(mag - 1.0f) <= band_ && dt > 0) {
    float alpha = tau_ / (tau_ + dt);
    fwd   = alpha * fwd + (1 - alpha) * accFwd;
    right = alpha * right + (1 - alpha) * accRight;
  }
  tilt_.fwd = fwd;
  tilt_.right = right;
  return tilt_;
}

}  // namespace balance
