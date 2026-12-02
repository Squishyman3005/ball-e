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

// Drive angle of a wheel at `azimuthDeg` around the body (0 = front, 90 = right side), for the two ways a wheel can
// meet the ball:
//  - radial (Ball-E): the wheel turns in the vertical plane through the robot's centre, so it pushes the robot
//    straight in toward / out from the centre along its own position. `flip` = +command pushes inward.
//    Equal commands on all three wheels cancel: this layout cannot spin the robot (no yaw control).
//  - tangential: the wheel's plane is at 90 deg to that, so it pushes along the tangent. `flip` picks the tangent.
//    Equal commands on all three wheels spin the robot.
inline float radialDriveAngle(float azimuthDeg, bool flip) { return azimuthDeg + (flip ? 180.0f : 0.0f); }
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
