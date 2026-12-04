// Drive motors: 3x GA25-370 gearmotor (12 V, 280 RPM output, 1:21.3) with hall quadrature encoders, each on a
// DRV8871 H-bridge, controlled by the ESP32-S3. Seen from above the wheels sit 120 deg apart:
//   Motor 1 = front (0 deg, 80 mm omni wheel), Motor 2 = 120 deg (back-right), Motor 3 = 240 deg (back-left).
//
// Wiring, per motor (pins in the MOTORS table below):
//   DRV8871 IN1 / IN2   -> the motor's in1 / in2 GPIOs
//   DRV8871 GND header  -> S3 GND (signal ground; a loose one stops the motor - use a screw terminal)
//   DRV8871 VM header   -> NOTHING (it carries battery voltage)
//   DRV8871 power +/-   -> 3S battery (+ through a fuse), 100-470 uF / 25 V+ capacitor across them
//   DRV8871 motor +/-   -> the motor's two power wires
//   Encoder 3V3 / GND   -> S3 3V3 / GND (NOT 5 V: the S3 pins are 3.3 V only). All three may share one 3V3 pin.
//   Encoder A / B       -> the motor's encA / encB GPIOs
// Encoder harness order (6 pins): motor -, encoder GND, A, B, encoder 3V3, motor +.
// Power on: S3 (USB) first, then the battery. Power off: battery first.
#pragma once
#include <stdint.h>
#include "drv8871.h"
#include "encoder_math.h"

struct MotorDef {
  const char *name;
  int   in1, in2;          // DRV8871 inputs
  int   encA, encB;        // encoder channels
  bool  motorReverse;      // flip if +command turns this wheel the wrong way
  bool  encReverse;        // flip if this encoder counts down while its motor runs at +command
  float wheelDiameterMm;   // omni wheel size, for surface speed (the ball sees surface speed, not RPM)
};

constexpr int MOTOR_COUNT = 3;
// GPIOs stay clear of the strapping pins (0, 3, 45, 46: an encoder holding 46 high at reset blocked flashing),
// USB (19/20), flash/PSRAM (26-37), UART0 (43/44), the IMU (include/imu_pins.h), the leg servos (robot_config.h)
// and battery sense (10). Encoders on 39/41/42 are JTAG pins, free because this board debugs over USB.
// GPIO47 as an output once failed to reach a driver on this board (likely a jumper); if M2 only drives one way,
// check its IN2 wire first. 38 or 48 (board revision) also feeds the onboard RGB LED: harmless here.
constexpr MotorDef MOTORS[MOTOR_COUNT] = {
  //  name       in1  in2  encA encB  motorRev  encRev  wheel mm
  {"M1 front",    5,   6,  42,  41,   false,    true,   80},
  {"M2 120deg",  48,  47,  39,  38,   false,    true,   48},
  {"M3 240deg",   8,   9,  17,  18,   false,    true,   48},
};

constexpr uint32_t MOTOR_PWM_HZ   = 20000;  // above hearing; DRV8871 is fine up to ~100 kHz
constexpr uint8_t  MOTOR_PWM_BITS = 10;     // 80 MHz / 20 kHz allows up to 11 bits on the S3

// Highest |command| the test firmware will send. The motors are 12 V parts on a 12.6 V-max 3S pack: 100% is OK.
constexpr float    MOTOR_MAX_CMD  = 1.0f;
constexpr float    MOTOR_SLEW_PER_SEC = 2.0f;  // command ramps at most 0 -> 100% in 0.5 s

constexpr int      ENC_PPR     = 11;     // pulses per motor-shaft rev per channel (GA25-370 hall encoder)
constexpr int      ENC_COUNTS_PER_MOTOR_REV = motor::countsPerMotorRev(ENC_PPR);  // 44
// Gearbox ratio (motor revs per output-shaft rev). The 12 V / 280 RPM GA25-370 is 1:21.3 (motor ~6000 RPM);
// measured ~260 RPM output at 100% on 12 V, consistent. 0 = unknown: output RPM is not printed.
constexpr float    MOTOR_GEAR_RATIO = 21.3f;
