// Gyro bias calibration and tilt estimation (complementary filter). Pure C++, robot frame (see frame.h).
#pragma once
#include "frame.h"

namespace balance {

// Averages gyro readings while the robot is still. If the readings are too noisy (someone is moving the robot),
// it throws the batch away and starts over, so a bumped calibration can't bake in a wrong bias.
class GyroBiasEstimator {
public:
  explicit GyroBiasEstimator(int samples = 1000, float maxStddevDps = 0.5f)
    : n_(samples), maxStd_(maxStddevDps) {}

  void add(Vec3 gyroDps);          // feed one sample (robot frame, deg/s)
  bool done() const { return done_; }
  Vec3 bias() const { return bias_; }
  int  restarts() const { return restarts_; }

private:
  int    n_;
  float  maxStd_;
  int    count_ = 0;
  double sum_[3] = {}, sumSq_[3] = {};
  bool   done_ = false;
  Vec3   bias_;
  int    restarts_ = 0;
};

struct Tilt {
  float fwd = 0, right = 0;          // degrees, see frame.h for signs
  float fwdRate = 0, rightRate = 0;  // degrees/second
};

// Complementary filter: integrates the gyro (smooth, but drifts) and pulls slowly toward the accelerometer's
// gravity direction (drift-free, but noisy and fooled by acceleration). tauSec sets how slowly: larger = trust
// the gyro longer. Accel correction is skipped while |accel| is far from 1 g (the robot is being shoved).
class TiltEstimator {
public:
  explicit TiltEstimator(float tauSec = 0.5f, float accelTrustBandG = 0.2f)
    : tau_(tauSec), band_(accelTrustBandG) {}

  // accelG and gyroDps in the robot frame; gyro already bias-corrected. dtSec = time since the last update.
  const Tilt &update(Vec3 accelG, Vec3 gyroDps, float dtSec);
  const Tilt &tilt() const { return tilt_; }
  void reset() { init_ = false; }

  // Tilt from the accelerometer alone (what the filter converges to at rest).
  static void accelTilt(Vec3 a, float &fwdDeg, float &rightDeg);

private:
  float tau_, band_;
  bool  init_ = false;
  Tilt  tilt_;
};

}  // namespace balance
