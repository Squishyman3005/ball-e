/*
  Robot firmware, integration-test stage (ESP32-S3): IMU + joystick -> one test wheel (360 servo).

    IMU (1 kHz, INT1-paced, glitch-filtered) -> tilt -> balance command --\
                                                                          +-> mixer (budget) -> servo
    ESP-NOW joystick packets (include/joystick_packet.h) -> user command -/
                         supervisor (IMU/joystick timeouts, tilt limit) gates both

  Startup: keep the robot still ~1 s while the gyro bias is measured.
  Serial (115200), 20 Hz lines:
    state=<ok|...> fwd=<deg> right=<deg> bal=<..> user=<..> out=<..> us=<pulse> joy=<nx,ny|stale>
  Serial keys:  0 = motor off (latched)   1 = motor on   m = toggle Fixed/Priority budget
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "ICM42688.h"
#include "control.h"
#include "imu_pins.h"
#include "joystick_packet.h"
#include "robot_config.h"
#include "servo_config.h"
#include "tilt.h"

using namespace balance;

// ---- joystick (ESP-NOW callback runs in the Wi-Fi task) ----------------------

static portMUX_TYPE   joyMux = portMUX_INITIALIZER_UNLOCKED;
static JoystickPacket joyLatest = {};
static uint32_t       joyAtMs = 0;
static bool           joyEver = false;

static void onReceive(const esp_now_recv_info_t *, const uint8_t *data, int len) {
  if (len != sizeof(JoystickPacket)) return;
  portENTER_CRITICAL(&joyMux);
  memcpy(&joyLatest, data, sizeof joyLatest);
  joyAtMs = millis();
  joyEver = true;
  portEXIT_CRITICAL(&joyMux);
}

// ---- IMU ---------------------------------------------------------------------

static icm42688::ICM42688 imu;
static volatile uint32_t  imuEdges = 0;
static void IRAM_ATTR onImuInt() { imuEdges = imuEdges + 1; }

static Vec3 toRobotAccel(const icm42688::Sample &s) { return imuMount().apply({s.ax, s.ay, s.az}); }
static Vec3 toRobotGyro(const icm42688::Sample &s) { return imuMount().apply({s.gx, s.gy, s.gz}); }

// ---- servo -------------------------------------------------------------------

static void servoWriteUs(float us) {
  uint32_t period = 1000000 / SERVO_HZ;
  ledcWrite(SERVO_PIN, (uint32_t)(us * (1u << SERVO_PWM_BITS) / period));
}
static void servoOff() { ledcWrite(SERVO_PIN, 0); }

// ---- state -------------------------------------------------------------------

static GyroBiasEstimator biasCal(1000, 0.5f);
static TiltEstimator     tiltEst(TILT_TAU_SEC);
static Supervisor        supervisor(supervisorConfig());
static Budget            budgetCfg = budget();
static bool              manualOff = false;
static uint32_t          lastEdgeSeen = 0, lastReadUs = 0;

static void halt(const char *why) {
  servoOff();
  Serial.printf("FATAL: %s - motor off\n", why);
  while (true) delay(1000);
}

void setup() {
  Serial.setTxBufferSize(1024);  // logging must never stall the control loop
  Serial.begin(115200);
  delay(300);
  Serial.println("\nrobot: integration test (IMU + joystick -> test wheel)");

  if (!ledcAttach(SERVO_PIN, SERVO_HZ, SERVO_PWM_BITS)) halt("servo PWM init failed");
  servoOff();

  if (!imuMount().valid()) halt("imuMount() in robot_config.h is not a valid axis mapping");
  if (imu.detect({IMU_PIN_SCL, IMU_PIN_SDA, IMU_PIN_SDO, IMU_PIN_CS}) == icm42688::Bus::None)
    halt("IMU not found (run the test_imu suite)");
  imu.softReset();
  imu.configure();
  pinMode(IMU_PIN_INT1, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(IMU_PIN_INT1), onImuInt, RISING);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) halt("ESP-NOW init failed");
  esp_now_register_recv_cb(onReceive);
  Serial.printf("ESP-NOW on channel %d, MAC %s\n", ESPNOW_CHANNEL, WiFi.macAddress().c_str());

  Serial.println("calibrating gyro: keep the robot STILL...");
  lastReadUs = micros();
}

static void handleKeys() {
  while (Serial.available()) {
    switch (Serial.read()) {
      case '0': manualOff = true;  Serial.println("motor OFF (press 1 to enable)"); break;
      case '1': manualOff = false; Serial.println("motor enabled"); break;
      case 'm':
        budgetCfg.mode = budgetCfg.mode == Budget::Fixed ? Budget::Priority : Budget::Fixed;
        Serial.printf("budget mode: %s\n", budgetCfg.mode == Budget::Fixed ? "Fixed" : "Priority");
        break;
    }
  }
}

void loop() {
  handleKeys();

  // Pace on the IMU's data-ready pulse (1 kHz); fall back to polling if INT1 stops.
  uint32_t edges = imuEdges;
  uint32_t nowUs = micros();
  if (edges == lastEdgeSeen && nowUs - lastReadUs < 1500) return;
  lastEdgeSeen = edges;

  icm42688::Sample s;
  bool ok = imu.read(s);
  uint32_t nowMs = millis();
  float dt = (nowUs - lastReadUs) * 1e-6f;
  lastReadUs = nowUs;

  static Tilt tilt;
  if (ok) {
    Vec3 g = toRobotGyro(s);
    if (!biasCal.done()) {
      biasCal.add(g);
      if (biasCal.done()) {
        Vec3 b = biasCal.bias();
        Serial.printf("gyro bias %+.2f %+.2f %+.2f dps (restarts: %d). Running.\n", b.x, b.y, b.z, biasCal.restarts());
      }
      return;  // motors stay off until calibrated
    }
    Vec3 b = biasCal.bias();
    tilt = tiltEst.update(toRobotAccel(s), {g.x - b.x, g.y - b.y, g.z - b.z}, dt);
    supervisor.imuSample(nowMs);
  }

  JoystickPacket joy;
  uint32_t joyAt;
  bool joyAny;
  portENTER_CRITICAL(&joyMux);
  joy = joyLatest; joyAt = joyAtMs; joyAny = joyEver;
  portEXIT_CRITICAL(&joyMux);
  if (joyAny) supervisor.joystickPacket(joyAt);

  supervisor.update(nowMs, tilt);

  Vec2 balanceCmd = balanceCommand(tilt, balanceGains());
  Vec2 userCmd = supervisor.userEnabled() ? Vec2{joy.nx, joy.ny} : Vec2{};
  WheelOutput out = mix(balanceCmd, userCmd, testWheel(), budgetCfg);

  bool run = supervisor.motorsEnabled() && !manualOff;
  float pulse = servoMap().pulseUs(run ? out.total : 0.0f);
  if (run) servoWriteUs(pulse); else servoOff();

  static uint32_t lastLogMs = 0;
  if (nowMs - lastLogMs >= 50) {
    lastLogMs = nowMs;
    const char *state = manualOff ? "manual-off" : Supervisor::reasonName(supervisor.reason());
    char joyStr[24];
    if (supervisor.userEnabled()) snprintf(joyStr, sizeof joyStr, "%+.2f,%+.2f", joy.nx, joy.ny);
    else snprintf(joyStr, sizeof joyStr, "stale");
    Serial.printf("state=%s fwd=%+6.1f right=%+6.1f bal=%+.2f user=%+.2f out=%+.2f us=%4.0f joy=%s\n",
                  state, tilt.fwd, tilt.right, out.balance, out.user, run ? out.total : 0.0f,
                  run ? pulse : 0.0f, joyStr);
  }
}
