/*
  Live IMU readout (ESP32-S3). Prints filtered readings at 20 Hz as name:value pairs, which work in a plain
  serial monitor and in Serial Plotter tools.
    pio run -e imu_monitor -t upload && pio device monitor -e imu_monitor
  Values are in the robot frame (include/robot_config.h): +Y forward, +X right, +Z up.
    ax ay az  accel (g)        gx gy gz  gyro (deg/s, bias removed after the first second)
    fwd right tilt (deg)       temp (C)  errs: bus errors / glitches the driver absorbed so far
  Keep the IMU still for the first second while the gyro bias is measured.
*/
#include <Arduino.h>
#include "ICM42688.h"
#include "imu_pins.h"
#include "robot_config.h"
#include "tilt.h"

using namespace balance;

static icm42688::ICM42688 imu;
static GyroBiasEstimator  biasCal(1000, 0.5f);
static TiltEstimator      tiltEst(TILT_TAU_SEC);

void setup() {
  holdLegServoSignalsLow();  // first: powered servos must never see a floating signal pin
  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(300);
  Serial.println("\nimu_monitor");
  if (imu.detect({IMU_PIN_SCL, IMU_PIN_SDA, IMU_PIN_SDO, IMU_PIN_CS}) == icm42688::Bus::None) {
    Serial.println("IMU not found - check wiring (run the test_imu suite)");
    while (true) delay(1000);
  }
  imu.softReset();
  imu.configure();
  Serial.printf("IMU on I2C 0x%02X. Keep it still: measuring gyro bias...\n", imu.i2cAddress());
}

void loop() {
  static uint32_t lastUs = micros(), lastPrintMs = 0;
  uint32_t nowUs = micros();
  if (nowUs - lastUs < 1000) return;  // ~1 kHz, matching the IMU's output rate
  float dt = (nowUs - lastUs) * 1e-6f;
  lastUs = nowUs;

  icm42688::Sample s;
  if (!imu.read(s)) return;
  Vec3 a = imuMount().apply({s.ax, s.ay, s.az});
  Vec3 g = imuMount().apply({s.gx, s.gy, s.gz});

  if (!biasCal.done()) {
    biasCal.add(g);
    if (biasCal.done()) {
      Vec3 b = biasCal.bias();
      Serial.printf("gyro bias %+.2f %+.2f %+.2f dps. Streaming.\n", b.x, b.y, b.z);
    }
    return;
  }
  Vec3 b = biasCal.bias();
  g = {g.x - b.x, g.y - b.y, g.z - b.z};
  const Tilt &t = tiltEst.update(a, g, dt);

  uint32_t nowMs = millis();
  if (nowMs - lastPrintMs < 50) return;
  lastPrintMs = nowMs;
  Serial.printf("ax:%+.3f ay:%+.3f az:%+.3f gx:%+7.2f gy:%+7.2f gz:%+7.2f fwd:%+6.1f right:%+6.1f temp:%.1f errs:%lu/%lu\n",
                a.x, a.y, a.z, g.x, g.y, g.z, t.fwd, t.right, s.tempC,
                (unsigned long)imu.busErrors(), (unsigned long)imu.filter().rejected());
}
