/*
  On-target unit tests for the ICM-42688-P on the robot board (ESP32-S3).
  Run with:   pio test -e receiver -f test_imu
  Keep the IMU still during the run (any orientation). Wiring: include/imu_pins.h.
  The test_filter_* tests use synthetic data and need no hardware; the rest talk to the IMU.
*/
#include <Arduino.h>
#include <math.h>
#include <unity.h>
#include "ICM42688.h"
#include "imu_pins.h"

using namespace icm42688;

static ICM42688 imu;
static volatile uint32_t int1Edges = 0;
static void IRAM_ATTR onInt1() { int1Edges = int1Edges + 1; }

#define REQUIRE_IMU() \
  if (imu.bus() == Bus::None) TEST_FAIL_MESSAGE("IMU not detected - see test_who_am_i")

static void note(const char *fmt, ...) {
  char buf[160];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  TEST_MESSAGE(buf);
}

struct Stats {
  float mean[6], stddev[6];  // ax ay az (g), gx gy gz (dps)
  float tempC;
  bool  azChanged;           // stuck-bus check
  int   good, failed;        // read() calls that returned a sample / gave up after retries
};

// Read n samples at the 1 kHz ODR through read() (retries + glitch filter) and compute per-axis mean/stddev.
static Stats collect(int n) {
  Stats s{};
  double sum[6] = {}, sumSq[6] = {};
  float firstAz = 0;
  imu.filter().reset();
  for (int i = 0; i < n; i++) {
    Sample v;
    if (!imu.read(v)) { s.failed++; delayMicroseconds(1000); continue; }
    int g = s.good++;
    if (g == 0) firstAz = v.az; else if (v.az != firstAz) s.azChanged = true;
    float vals[6] = {v.ax, v.ay, v.az, v.gx, v.gy, v.gz};
    for (int k = 0; k < 6; k++) { sum[k] += vals[k]; sumSq[k] += (double)vals[k] * vals[k]; }
    s.tempC += v.tempC;
    delayMicroseconds(1000);
  }
  int m = s.good > 0 ? s.good : 1;
  s.tempC /= m;
  for (int k = 0; k < 6; k++) {
    s.mean[k]   = sum[k] / m;
    s.stddev[k] = sqrt(fmax(0.0, sumSq[k] / m - (sum[k] / m) * (sum[k] / m)));
  }
  return s;
}

// ---- glitch filter: pure logic, synthetic data, no hardware needed -------

static RawSample rest(int16_t noise = 0) {  // board flat and still: +1 g on Z, small gyro bias
  return {0, (int16_t)(10 + noise), (int16_t)(-5 - noise), (int16_t)(8192 + noise),
          (int16_t)(-30 + noise), (int16_t)(-12 - noise), (int16_t)(-8 + noise)};
}

void test_filter_passes_smooth_data() {
  GlitchFilter f;
  for (int i = 0; i < 200; i++) TEST_ASSERT_TRUE(f.accept(rest((int16_t)((i * 37) % 41 - 20))));  // +-20 LSB noise
  TEST_ASSERT_EQUAL_UINT32(0, f.rejected());
}

void test_filter_rejects_gyro_spike() {
  GlitchFilter f;
  f.accept(rest());
  RawSample spike = rest(); spike.gx += 1640;  // +100 dps for one sample
  TEST_ASSERT_FALSE(f.accept(spike));
  TEST_ASSERT_TRUE(f.accept(rest()));
  TEST_ASSERT_EQUAL_UINT32(1, f.rejected());
}

void test_filter_rejects_bench_corruption() {
  // Real corrupted sample captured on the bench: ay jumped from -6216 to -1 (0xFFFF), ~0.76 g in 1 ms.
  GlitchFilter f;
  RawSample good = {0, -60, -6216, 5396, -30, -12, -8};
  f.accept(good);
  RawSample bad = good; bad.ay = -1; bad.az = -1;
  TEST_ASSERT_FALSE(f.accept(bad));
  TEST_ASSERT_TRUE(f.accept(good));
}

void test_filter_accepts_persistent_step() {
  // A real, sustained change (e.g. an impact) must get through after maxStreak (2) rejections.
  GlitchFilter f;
  f.accept(rest());
  RawSample hit = rest(); hit.gz += 3280;  // +200 dps and stays there
  TEST_ASSERT_FALSE(f.accept(hit));
  TEST_ASSERT_FALSE(f.accept(hit));
  TEST_ASSERT_TRUE(f.accept(hit));
  TEST_ASSERT_TRUE(f.accept(hit));  // and keeps tracking afterwards
}

// ---- tests ----------------------------------------------------------------

void test_who_am_i() {
  Bus b = imu.detect({IMU_PIN_SCL, IMU_PIN_SDA, IMU_PIN_SDO, IMU_PIN_CS});
  if (b == Bus::Spi) note("found ICM-42688-P on SPI (SCLK=%d MOSI=%d MISO=%d CS=%d)", IMU_PIN_SCL, IMU_PIN_SDA, IMU_PIN_SDO, IMU_PIN_CS);
  if (b == Bus::I2c) note("found ICM-42688-P on I2C at 0x%02X (SDA=%d SCL=%d)", imu.i2cAddress(), IMU_PIN_SDA, IMU_PIN_SCL);
  TEST_ASSERT_TRUE_MESSAGE(b != Bus::None,
    "No WHO_AM_I=0x47 on I2C. Check VCC->3V3, GND->GND, SCL->GPIO12, SDA->GPIO11, SDO->GPIO13; CS unconnected.");
  TEST_ASSERT_EQUAL_HEX8(WHO_AM_I_VALUE, imu.readReg(REG_WHO_AM_I));
}

void test_soft_reset_restores_defaults() {
  REQUIRE_IMU();
  imu.writeReg(REG_PWR_MGMT0, 0x0F);
  imu.softReset();
  TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x00, imu.readReg(REG_PWR_MGMT0), "PWR_MGMT0 not reset (sensors should be off)");
  TEST_ASSERT_BITS_HIGH_MESSAGE(INT_STATUS_RESET_DONE, imu.readReg(REG_INT_STATUS), "RESET_DONE not flagged");
  TEST_ASSERT_EQUAL_HEX8_MESSAGE(WHO_AM_I_VALUE, imu.readReg(REG_WHO_AM_I), "lost the chip after reset");
}

void test_config_registers_read_back() {
  REQUIRE_IMU();
  imu.configure();
  TEST_ASSERT_EQUAL_HEX8(GYRO_CONFIG0_VALUE, imu.readReg(REG_GYRO_CONFIG0));
  TEST_ASSERT_EQUAL_HEX8(ACCEL_CONFIG0_VALUE, imu.readReg(REG_ACCEL_CONFIG0));
  TEST_ASSERT_EQUAL_HEX8(0x0F, imu.readReg(REG_PWR_MGMT0));
  TEST_ASSERT_EQUAL_HEX8(1 << 3, imu.readReg(REG_INT_SOURCE0));
}

void test_data_ready_flag_sets() {
  REQUIRE_IMU();
  imu.readReg(REG_INT_STATUS);  // clear
  uint32_t start = millis();
  bool ready = false;
  while (!ready && millis() - start < 20) ready = imu.readReg(REG_INT_STATUS) & INT_STATUS_DATA_RDY;
  TEST_ASSERT_TRUE_MESSAGE(ready, "DATA_RDY never set within 20 ms at 1 kHz ODR");
}

void test_int1_pin_pulses_at_odr() {
  REQUIRE_IMU();
  pinMode(IMU_PIN_INT1, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(IMU_PIN_INT1), onInt1, RISING);
  int1Edges = 0;
  delay(200);
  detachInterrupt(digitalPinToInterrupt(IMU_PIN_INT1));
  uint32_t edges = int1Edges;
  float hz = edges / 0.2f;
  note("INT1: %lu pulses in 200 ms = %.0f Hz (expect ~%.0f)", (unsigned long)edges, hz, ODR_HZ);
  TEST_ASSERT_NOT_EQUAL_MESSAGE(0, edges, "No pulses on INT1 - is the INT/INT1 pin wired to GPIO14?");
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.1f * ODR_HZ, ODR_HZ, hz, "INT1 rate is off from the configured ODR");
}

void test_bus_error_rate() {
  // Raw link quality (no retries, no filter). Long wires + breadboard: ~1-2% today. Above 5% the link is unfit.
  REQUIRE_IMU();
  int failed = 0;
  for (int i = 0; i < 1000; i++) { RawSample r; if (!imu.readRaw(r)) failed++; delayMicroseconds(1000); }
  note("raw link: %d/1000 burst reads failed on the bus (%.1f%%)", failed, failed / 10.0f);
  TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(50, failed, "more than 5% of raw reads failing - check wiring / connections");
}

void test_filtered_reads_never_give_up() {
  // What the robot sees: read() with retries + glitch filter should essentially always deliver a sample.
  REQUIRE_IMU();
  uint32_t busBefore = imu.busErrors(), rejBefore = imu.filter().rejected();
  Stats s = collect(1000);
  note("read(): %d/1000 gave up; absorbed %lu bus errors and %lu glitches", s.failed,
       (unsigned long)(imu.busErrors() - busBefore), (unsigned long)(imu.filter().rejected() - rejBefore));
  TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(1, s.failed, "read() gave up more than once in 1000 - link too unreliable");
}

void test_samples_are_live() {
  // Unfiltered on purpose: catches sensors that are off (-32768) or registers that never change.
  REQUIRE_IMU();
  int good = 0;
  bool invalid = false, changed = false;
  int16_t firstAz = 0;
  for (int i = 0; i < 100; i++) {
    RawSample r;
    if (imu.readRaw(r)) {
      if (r.ax == INVALID_SAMPLE || r.gx == INVALID_SAMPLE || r.temp == INVALID_SAMPLE) invalid = true;
      if (good++ == 0) firstAz = r.az; else if (r.az != firstAz) changed = true;
    }
    delayMicroseconds(1000);
  }
  TEST_ASSERT_GREATER_THAN_INT_MESSAGE(90, good, "too many failed reads to judge");
  TEST_ASSERT_FALSE_MESSAGE(invalid, "got -32768 (sensor reports data invalid / not powered on)");
  TEST_ASSERT_TRUE_MESSAGE(changed, "accel Z identical for 100 samples - data registers look stuck");
}

void test_accel_measures_one_g_at_rest() {
  REQUIRE_IMU();
  Stats s = collect(500);
  float mag = sqrtf(s.mean[0] * s.mean[0] + s.mean[1] * s.mean[1] + s.mean[2] * s.mean[2]);
  note("accel mean  x=%+.3f y=%+.3f z=%+.3f g  |a|=%.3f g", s.mean[0], s.mean[1], s.mean[2], mag);
  note("accel noise x=%.4f y=%.4f z=%.4f g (1 sigma)", s.stddev[0], s.stddev[1], s.stddev[2]);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.10f, 1.0f, mag, "|accel| should be ~1 g when still");
  for (int k = 0; k < 3; k++) TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(0.02f, s.stddev[k], "accel noisy - is the board moving?");
}

void test_gyro_near_zero_at_rest() {
  REQUIRE_IMU();
  Stats s = collect(500);
  note("gyro mean  x=%+.3f y=%+.3f z=%+.3f dps (this is the bias to calibrate out)", s.mean[3], s.mean[4], s.mean[5]);
  note("gyro noise x=%.3f y=%.3f z=%.3f dps (1 sigma)", s.stddev[3], s.stddev[4], s.stddev[5]);
  for (int k = 3; k < 6; k++) {
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(3.0f, 0.0f, s.mean[k], "gyro bias > 3 dps - board moving or sensor bad");
    TEST_ASSERT_LESS_THAN_FLOAT_MESSAGE(0.5f, s.stddev[k], "gyro noisy - is the board moving?");
  }
}

void test_temperature_plausible() {
  REQUIRE_IMU();
  Stats s = collect(20);
  note("die temperature %.1f C", s.tempC);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(30.0f, 30.0f, s.tempC, "temperature outside 0..60 C");
}

void setUp() {}
void tearDown() {}

void setup() {
  delay(2000);  // let the serial port settle after the board resets
  UNITY_BEGIN();
  RUN_TEST(test_filter_passes_smooth_data);
  RUN_TEST(test_filter_rejects_gyro_spike);
  RUN_TEST(test_filter_rejects_bench_corruption);
  RUN_TEST(test_filter_accepts_persistent_step);
  RUN_TEST(test_who_am_i);
  RUN_TEST(test_soft_reset_restores_defaults);
  RUN_TEST(test_config_registers_read_back);
  RUN_TEST(test_data_ready_flag_sets);
  RUN_TEST(test_int1_pin_pulses_at_odr);
  RUN_TEST(test_bus_error_rate);
  RUN_TEST(test_filtered_reads_never_give_up);
  RUN_TEST(test_samples_are_live);
  RUN_TEST(test_accel_measures_one_g_at_rest);
  RUN_TEST(test_gyro_near_zero_at_rest);
  RUN_TEST(test_temperature_plausible);
  UNITY_END();
}

void loop() {}
