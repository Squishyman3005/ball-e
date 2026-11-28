// Robot frame and IMU mounting. Pure C++ (no Arduino) so it unit-tests on the PC.
//
// Robot frame (seen from above, robot upright):  +X = right, +Y = forward, +Z = up.
// Tilt conventions used throughout lib/balance:
//   tilt.fwd   > 0  when the robot leans forward  (nose down)
//   tilt.right > 0  when the robot leans right    (right side down)
// Command vectors (balance and joystick) are (x = right, y = forward), magnitude <= 1.
#pragma once
#include <math.h>
#include <stdint.h>

namespace balance {

struct Vec2 {
  float x = 0, y = 0;  // right, forward
};

struct Vec3 {
  float x = 0, y = 0, z = 0;
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float length(Vec2 v) { return sqrtf(v.x * v.x + v.y * v.y); }

// Scale v down (keeping direction) so its length is at most maxLen.
inline Vec2 clampLength(Vec2 v, float maxLen) {
  float len = length(v);
  if (len <= maxLen || len == 0) return v;
  return {v.x * maxLen / len, v.y * maxLen / len};
}

// How the IMU is mounted: robot = m * sensor, where m is a signed permutation matrix (each row and column has
// exactly one +1 or -1). Identity = IMU flat, chip up, printed +Y arrow pointing at the robot's front.
struct Mount {
  int8_t m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

  Vec3 apply(Vec3 s) const {
    return {m[0][0] * s.x + m[0][1] * s.y + m[0][2] * s.z,
            m[1][0] * s.x + m[1][1] * s.y + m[1][2] * s.z,
            m[2][0] * s.x + m[2][1] * s.y + m[2][2] * s.z};
  }

  bool valid() const {  // signed permutation check: catches typos in a mounting config
    for (int i = 0; i < 3; i++) {
      int row = 0, col = 0;
      for (int j = 0; j < 3; j++) {
        if (m[i][j] < -1 || m[i][j] > 1) return false;
        row += m[i][j] != 0;
        col += m[j][i] != 0;
      }
      if (row != 1 || col != 1) return false;
    }
    return true;
  }
};

}  // namespace balance
