// ICM-42688-P wiring on the robot board (ESP32-S3).
//
// This breakout's CS pin is tied directly to VCC (on the board or its breadboard row): a GPIO cannot pull it
// low, and grounding it shorts the IMU supply. So SPI is unavailable and the IMU runs on I2C.
// Leave the board's CS pin UNCONNECTED and never ground it.
#pragma once

constexpr int IMU_PIN_SCL  = 2;   // board label SCL  (moved off 12: GPIO11/12 now drive Motor 1)
constexpr int IMU_PIN_SDA  = 1;   // board label SDA
constexpr int IMU_PIN_SDO  = 13;  // board label SDO: address select, held high by a weak pull-up -> 0x69
constexpr int IMU_PIN_INT1 = 14;  // board label INT / INT1 (data-ready interrupt)
constexpr int IMU_PIN_CS   = -1;  // not connected (see above). Set to a GPIO only on a board with a usable CS.
