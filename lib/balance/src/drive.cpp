#include "drive.h"

namespace balance {

void wheelSizeScales(const float d[WHEEL_COUNT], float out[WHEEL_COUNT]) {
  float smallest = 0;
  for (int i = 0; i < WHEEL_COUNT; i++)
    if (d[i] > 0 && (smallest == 0 || d[i] < smallest)) smallest = d[i];
  for (int i = 0; i < WHEEL_COUNT; i++) out[i] = (d[i] > 0 && smallest > 0) ? smallest / d[i] : 1.0f;
}

DriveOutput wheelCommands(Vec2 balanceCmd, Vec2 userCmd, float yaw, const WheelGeom geom[WHEEL_COUNT],
                          const Budget &budget) {
  DriveOutput o;
  yaw = clampf(yaw, -1.0f, 1.0f);
  for (int i = 0; i < WHEEL_COUNT; i++) {
    Wheel w;
    w.driveAngleDeg = geom[i].driveAngleDeg;
    o.mix[i] = mix(balanceCmd, userCmd, w, budget);
    o.cmd[i] = clampf(o.mix[i].total + yaw, -1.0f, 1.0f) * clampf(geom[i].sizeScale, 0.0f, 1.0f);
  }
  return o;
}

}  // namespace balance
