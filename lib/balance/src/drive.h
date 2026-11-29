// Three-wheel drive mixing for the ballbot. Pure C++, robot frame (see frame.h).
//
// Each omni wheel pushes the ball along one direction (its drive angle). For each wheel the balance and joystick
// vectors are shared with mix() (control.h), a yaw term is added (the same on every wheel: spins the robot about
// its vertical axis), and the result is scaled for wheel size so equal commands give equal surface speeds.
#pragma once
#include "control.h"

namespace balance {

constexpr int WHEEL_COUNT = 3;

struct WheelGeom {
  float driveAngleDeg = 0;  // direction this wheel pushes at +1, from forward toward right, seen from above
  float sizeScale = 1;      // smallestDiameter / thisDiameter: a bigger wheel needs less turning for the same speed
};

// Drive angle of a tangentially mounted wheel at `azimuthDeg` around the body (0 = front, 90 = right side).
// A tangential wheel pushes at 90 deg to its position; `flip` picks which of the two tangents +command means.
inline float tangentialDriveAngle(float azimuthDeg, bool flip) { return azimuthDeg + (flip ? -90.0f : 90.0f); }

// out[i] = min(diameters) / diameters[i]. Non-positive diameters give 1 (no scaling).
void wheelSizeScales(const float diametersMm[WHEEL_COUNT], float out[WHEEL_COUNT]);

struct DriveOutput {
  WheelOutput mix[WHEEL_COUNT];  // per wheel: balance / user / total shares before yaw and size scaling
  float cmd[WHEEL_COUNT];        // final motor command, -1..1
};

// yaw: -1..1, added to every wheel after mixing (positive = all wheels at +command).
DriveOutput wheelCommands(Vec2 balanceCmd, Vec2 userCmd, float yaw, const WheelGeom geom[WHEEL_COUNT],
                          const Budget &budget);

}  // namespace balance
