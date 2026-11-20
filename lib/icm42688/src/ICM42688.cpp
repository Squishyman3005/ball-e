#include "ICM42688.h"

namespace icm42688 {

Bus ICM42688::detect(const Pins &pins, uint32_t spiHz, uint32_t i2cHz) {
  pins_ = pins;

  // SPI only if a CS pin is given: mode 0 (the chip accepts 0 or 3), MSB first, read = 0x80 | reg.
  if (pins.cs >= 0) {
    pinMode(pins.cs, OUTPUT);
    digitalWrite(pins.cs, HIGH);
    spiSettings_ = SPISettings(spiHz, MSBFIRST, SPI_MODE0);
    spi_.begin(pins.sclk, pins.miso, pins.mosi, -1);
    bus_ = Bus::Spi;
    delay(1);
    readReg(REG_WHO_AM_I);  // first transaction after power-up can be a dummy
    if (readReg(REG_WHO_AM_I) == WHO_AM_I_VALUE) return bus_;
    spi_.end();
    digitalWrite(pins.cs, HIGH);  // I2C needs CS high, or the chip may treat traffic as SPI
  }

  // I2C. SDO selects the address (low 0x68, high 0x69). If it's wired to a GPIO and left floating the
  // address wanders and ~2/3 of reads fail, so hold it with a weak pull-up (harmless if SDO is hard-strapped).
  if (pins.miso >= 0) {
    pinMode(pins.miso, INPUT_PULLUP);
    delay(1);
  }
  Wire.begin(pins.mosi, pins.sclk, i2cHz);
  bus_ = Bus::I2c;
  for (uint8_t addr : {0x68, 0x69}) {
    i2cAddr_ = addr;
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0 && readReg(REG_WHO_AM_I) == WHO_AM_I_VALUE) return bus_;
  }
  Wire.end();

  bus_ = Bus::None;
  i2cAddr_ = 0;
  return bus_;
}

bool ICM42688::readRegs(uint8_t reg, uint8_t *buf, size_t len) {
  if (bus_ == Bus::Spi) {
    spi_.beginTransaction(spiSettings_);
    digitalWrite(pins_.cs, LOW);
    spi_.transfer(0x80 | reg);
    for (size_t i = 0; i < len; i++) buf[i] = spi_.transfer(0x00);
    digitalWrite(pins_.cs, HIGH);
    spi_.endTransaction();
    return true;
  }
  if (bus_ == Bus::I2c) {
    Wire.beginTransmission(i2cAddr_);
    Wire.write(reg);
    bool ok = Wire.endTransmission(false) == 0;  // repeated start
    size_t got = ok ? Wire.requestFrom(i2cAddr_, (uint8_t)len) : 0;
    for (size_t i = 0; i < len; i++) buf[i] = i < got ? Wire.read() : 0xFF;
    return got == len;
  }
  memset(buf, 0xFF, len);
  return false;
}

uint8_t ICM42688::readReg(uint8_t reg) {
  uint8_t v;
  return readRegs(reg, &v, 1) ? v : 0xFF;
}

bool ICM42688::writeReg(uint8_t reg, uint8_t value) {
  if (bus_ == Bus::Spi) {
    spi_.beginTransaction(spiSettings_);
    digitalWrite(pins_.cs, LOW);
    spi_.transfer(reg & 0x7F);
    spi_.transfer(value);
    digitalWrite(pins_.cs, HIGH);
    spi_.endTransaction();
    return true;
  }
  if (bus_ == Bus::I2c) {
    Wire.beginTransmission(i2cAddr_);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
  }
  return false;
}

void ICM42688::softReset() {
  writeReg(REG_BANK_SEL, 0);
  writeReg(REG_DEVICE_CONFIG, 0x01);
  delay(2);  // datasheet: wait 1 ms after soft reset
}

void ICM42688::configure() {
  writeReg(REG_BANK_SEL, 0);
  writeReg(REG_GYRO_CONFIG0, GYRO_CONFIG0_VALUE);
  writeReg(REG_ACCEL_CONFIG0, ACCEL_CONFIG0_VALUE);
  writeReg(REG_INT_CONFIG, 0x03);    // INT1: pulsed, push-pull, active high
  writeReg(REG_INT_CONFIG1, 0x00);   // clear INT_ASYNC_RESET (datasheet requirement), 100 us pulses
  writeReg(REG_INT_SOURCE0, 1 << 3); // data ready -> INT1
  writeReg(REG_PWR_MGMT0, 0x0F);     // gyro + accel in low-noise mode
  delay(50);  // gyro needs ~30 ms to start; no register writes for 200 us after PWR_MGMT0
}

bool ICM42688::readRaw(RawSample &out) {
  uint8_t b[14];
  if (!readRegs(REG_TEMP_DATA1, b, sizeof b)) return false;
  // If the chip lets go of SDA mid-read, I2C still "succeeds" but the remaining bytes read 0xFF.
  // All three gyro axes at exactly -1 is vanishingly rare for real data, so treat it as a glitch.
  bool trailingFF = true;
  for (int i = 8; i < 14; i++) trailingFF &= b[i] == 0xFF;
  if (trailingFF) return false;
  auto be16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  out.temp = be16(0);
  out.ax = be16(2);  out.ay = be16(4);  out.az = be16(6);
  out.gx = be16(8);  out.gy = be16(10); out.gz = be16(12);
  return true;
}

bool ICM42688::read(RawSample &out, int retries) {
  for (int attempt = 0; attempt <= retries; attempt++) {
    RawSample r;
    if (!readRaw(r)) { busErrors_++; continue; }
    if (!filter_.accept(r)) continue;
    out = r;
    return true;
  }
  return false;
}

bool ICM42688::read(Sample &out, int retries) {
  RawSample r;
  if (!read(r, retries)) return false;
  out = scale(r);
  return true;
}

bool GlitchFilter::accept(const RawSample &s) {
  if (!have_) { last_ = s; have_ = true; return true; }
  auto jump = [](int16_t a, int16_t b) { return abs((int32_t)a - (int32_t)b); };
  int32_t da = max(jump(s.ax, last_.ax), max(jump(s.ay, last_.ay), jump(s.az, last_.az)));
  int32_t dg = max(jump(s.gx, last_.gx), max(jump(s.gy, last_.gy), jump(s.gz, last_.gz)));
  if (da <= maxAccel_ && dg <= maxGyro_) { last_ = s; streak_ = 0; return true; }
  if (++streak_ > maxStreak_) { last_ = s; streak_ = 0; return true; }  // jump persisted: it's real
  rejected_++;
  return false;
}

Sample ICM42688::scale(const RawSample &r) {
  return {
    r.temp / 132.48f + 25.0f,
    r.ax / ACCEL_LSB_PER_G, r.ay / ACCEL_LSB_PER_G, r.az / ACCEL_LSB_PER_G,
    r.gx / GYRO_LSB_PER_DPS, r.gy / GYRO_LSB_PER_DPS, r.gz / GYRO_LSB_PER_DPS,
  };
}

}  // namespace icm42688
