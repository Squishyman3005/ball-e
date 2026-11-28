// Drive motors: 3x GA25-370 gearmotor (12 V, 280 RPM output, 1:21.3) with hall quadrature encoders, each on a
// DRV8871 H-bridge, controlled by the ESP32-S3. Seen from above the wheels sit 120 deg apart:
//   Motor 1 = front (0 deg, 82 mm omni wheel), Motor 2 = 120 deg (back-right), Motor 3 = 240 deg (back-left).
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
// GPIOs avoid the S3 boot pins (0, 3, 45, 46), USB (19/20), flash/PSRAM (26-37), UART0 (43/44), and the pins
// reserved for the IMU (include/imu_pins.h: SDA 1, SCL 2, SDO 13, INT1 14) and battery sense (10).
// 40-42 are JTAG pins, free because this board debugs over USB (GPIO39 is unused: on this board its output never
// reached the driver, so M3 IN1 is on 47). Their reset-time pull state isn't
// guaranteed, so a 10k pull-down from each DRV8871 IN pin to GND keeps every motor still while the S3 boots.
constexpr MotorDef MOTORS[MOTOR_COUNT] = {
  //  name       in1  in2  encA encB  motorRev  encRev  wheel mm
  {"M1 front",   11,  12,   6,   7,   false,    true,   82},  // bench- and battery-tested
  {"M2 120deg",   4,   5,  15,  17,   false,    true,   48},  // battery-tested; motorReverse still to be set for the ballbot convention
  {"M3 240deg",  47,  40,  41,  42,   false,    true,   48},  // battery-tested; IN1 moved off GPIO39 (its output never reached the driver)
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
