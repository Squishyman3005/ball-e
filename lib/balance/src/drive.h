// Three-wheel drive mixing for the ballbot. Pure C++, robot frame (see frame.h).
//
// Each omni wheel pushes the ball along one direction (its drive angle). For each wheel the balance and joystick
// vectors are shared with mix() (control.h), and the result is scaled for wheel size so equal commands give equal
// surface speeds.
// The wheels are mounted radially: each rolls along its own leg (seen from above it points in/out), so driving one
// moves the robot along that leg's direction. Three radial wheels can't turn the ball about the vertical axis, so
// there is no yaw control, and a translation always gives commands that sum to 0 (an equal command on all three
// would only make them fight).
#pragma once
#include "control.h"

namespace balance {

constexpr int WHEEL_COUNT = 3;

struct WheelGeom {
  float driveAngleDeg = 0;  // direction this wheel pushes at +1, from forward toward right, seen from above
  float sizeScale = 1;      // smallestDiameter / thisDiameter: a bigger wheel needs less turning for the same speed
};

// Drive angle of a radially mounted wheel at `azimuthDeg` around the body (0 = front, 90 = right side): it pushes
// the robot outward along its leg (flip = false) or inward (flip = true) at +command.
inline float radialDriveAngle(float azimuthDeg, bool flip) { return azimuthDeg + (flip ? 180.0f : 0.0f); }

// out[i] = min(diameters) / diameters[i]. Non-positive diameters give 1 (no scaling).
void wheelSizeScales(const float diametersMm[WHEEL_COUNT], float out[WHEEL_COUNT]);

struct DriveOutput {
  WheelOutput mix[WHEEL_COUNT];  // per wheel: balance / user / total shares before size scaling
  float cmd[WHEEL_COUNT];        // final motor command, -1..1 (all wheels scaled down together if one would exceed 1)
};

DriveOutput wheelCommands(Vec2 balanceCmd, Vec2 userCmd, const WheelGeom geom[WHEEL_COUNT], const Budget &budget);

// The ball's rolling velocity in the drive frame (x = right, y = forward, the frame of balance and push vectors),
// from each wheel's measured surface speed (mm/s, + = the direction a +command drives). Each wheel sees the
// projection of that velocity onto its drive direction; for three wheels 120 deg apart the exact inverse is
// 2/3 * sum(speed_i * direction_i). A slipping wheel makes it wrong, like any odometry.
Vec2 ballVelocity(const float surfaceMmS[WHEEL_COUNT], const WheelGeom geom[WHEEL_COUNT]);

// The same, but robust to one slipping wheel. Gripping radial wheels' surface speeds sum to ~0; when the sum
// exceeds slipMmS, the wheel turning fastest is taken to be the one slipping (on this robot a slipping wheel always
// overspins while the others stall or grip) and the velocity is solved from the other two alone.
Vec2 ballVelocitySlipSafe(const float surfaceMmS[WHEEL_COUNT], const WheelGeom geom[WHEEL_COUNT], float slipMmS);

}  // namespace balance
