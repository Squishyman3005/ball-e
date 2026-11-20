// Minimal ICM-42688-P driver: SPI or I2C, register access, accel/gyro/temp reads.
// Register addresses and bit fields are from the TDK ICM-42688-P datasheet (DS-000347), user bank 0.
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>

namespace icm42688 {

// User bank 0 registers
constexpr uint8_t REG_DEVICE_CONFIG = 0x11;  // bit0 SOFT_RESET_CONFIG
constexpr uint8_t REG_INT_CONFIG    = 0x14;  // INT1 mode / drive / polarity
constexpr uint8_t REG_TEMP_DATA1    = 0x1D;  // temp, then accel X/Y/Z, then gyro X/Y/Z: 14 bytes, big endian
constexpr uint8_t REG_INT_STATUS    = 0x2D;  // bit4 RESET_DONE, bit3 DATA_RDY (cleared on read)
constexpr uint8_t REG_PWR_MGMT0     = 0x4E;  // [3:2] GYRO_MODE, [1:0] ACCEL_MODE
constexpr uint8_t REG_GYRO_CONFIG0  = 0x4F;  // [7:5] GYRO_FS_SEL, [3:0] GYRO_ODR
constexpr uint8_t REG_ACCEL_CONFIG0 = 0x50;  // [7:5] ACCEL_FS_SEL, [3:0] ACCEL_ODR
constexpr uint8_t REG_INT_CONFIG1   = 0x64;  // bit4 INT_ASYNC_RESET (datasheet: must be cleared)
constexpr uint8_t REG_INT_SOURCE0   = 0x65;  // bit3 UI_DRDY_INT1_EN
constexpr uint8_t REG_WHO_AM_I      = 0x75;
constexpr uint8_t REG_BANK_SEL      = 0x76;

constexpr uint8_t WHO_AM_I_VALUE  = 0x47;
constexpr uint8_t INT_STATUS_RESET_DONE = 1 << 4;
constexpr uint8_t INT_STATUS_DATA_RDY   = 1 << 3;
constexpr int16_t INVALID_SAMPLE  = -32768;  // what the data registers hold while a sensor is off

// Settings applied by configure(): 1 kHz ODR, +-4 g, +-2000 dps.
constexpr uint8_t GYRO_CONFIG0_VALUE  = (0b000 << 5) | 0b0110;  // +-2000 dps, 1 kHz
constexpr uint8_t ACCEL_CONFIG0_VALUE = (0b010 << 5) | 0b0110;  // +-4 g,      1 kHz
constexpr float   ACCEL_LSB_PER_G     = 8192.0f;
constexpr float   GYRO_LSB_PER_DPS    = 16.4f;
constexpr float   ODR_HZ              = 1000.0f;

enum class Bus { None, Spi, I2c };

struct RawSample {
  int16_t temp;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

struct Sample {
  float tempC;
  float ax, ay, az;  // g
  float gx, gy, gz;  // deg/s
};

// Rejects samples that jump impossibly far from the previous accepted one: I2C corruption on long wires
// shows up as isolated wild samples (e.g. trailing 0xFF bytes, bit-shifted values). Pure logic, no hardware.
// A jump that persists for more than maxStreak consecutive samples is accepted as real motion (e.g. an impact),
// so the filter can never lock out.
class GlitchFilter {
public:
  // Defaults (raw LSB at +-4 g / +-2000 dps) assume consecutive samples ~1 ms apart: 0.5 g or 50 dps in 1 ms
  // is far beyond what the robot body does, but well below the corruption seen on the bench (0.7 g+, 100 dps+).
  explicit GlitchFilter(int32_t maxAccelJump = 4096, int32_t maxGyroJump = 820, uint8_t maxStreak = 2)
    : maxAccel_(maxAccelJump), maxGyro_(maxGyroJump), maxStreak_(maxStreak) {}

  bool accept(const RawSample &s);  // true = keep the sample
  void reset() { have_ = false; streak_ = 0; }
  uint32_t rejected() const { return rejected_; }

private:
  int32_t   maxAccel_, maxGyro_;
  uint8_t   maxStreak_;
  RawSample last_{};
  bool      have_ = false;
  uint8_t   streak_ = 0;
  uint32_t  rejected_ = 0;
};

struct Pins {
  int sclk, mosi, miso, cs;  // SPI; I2C uses mosi as SDA, sclk as SCL, miso as SDO (address select).
                             // cs < 0: no CS pin, skip SPI entirely and never drive CS.
};

class ICM42688 {
public:
  // Try SPI first (only if pins.cs >= 0); if WHO_AM_I doesn't match, try I2C at 0x68 then 0x69.
  // Returns the bus the chip answered on (Bus::None if nothing did).
  Bus detect(const Pins &pins, uint32_t spiHz = 1000000, uint32_t i2cHz = 400000);

  Bus     bus() const { return bus_; }
  uint8_t i2cAddress() const { return i2cAddr_; }

  // Read helpers return false on an I2C NACK / short read (SPI has no ACK, so it always returns true).
  // readReg returns 0xFF on failure.
  uint8_t readReg(uint8_t reg);
  bool    writeReg(uint8_t reg, uint8_t value);
  bool    readRegs(uint8_t reg, uint8_t *buf, size_t len);

  void softReset();                // blocks ~2 ms; registers return to defaults
  void configure();                // ODR/FS above, INT1 data-ready push-pull active-high pulse, sensors on (blocks ~50 ms)
  bool readRaw(RawSample &out);    // one unfiltered read; false if the bus read failed: discard the sample

  // What the robot should use: readRaw + glitch filter, retrying up to `retries` extra times on a failed or
  // rejected read. False only if every attempt failed. Call reset() on filter() after a long gap in reads.
  bool read(Sample &out, int retries = 2);
  bool read(RawSample &out, int retries = 2);
  GlitchFilter &filter() { return filter_; }
  uint32_t busErrors() const { return busErrors_; }  // failed raw reads seen by read()

  static Sample scale(const RawSample &raw);

private:
  GlitchFilter filter_;
  uint32_t busErrors_ = 0;
  Bus      bus_ = Bus::None;
  Pins     pins_{};
  SPIClass spi_{FSPI};
  SPISettings spiSettings_;
  uint8_t  i2cAddr_ = 0;
};

}  // namespace icm42688
