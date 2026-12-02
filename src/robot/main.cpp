/*
  Robot firmware (ESP32-S3): IMU + joystick -> PD balance -> three omni-wheel motors.
    pio run -e robot -t upload        legs fixed in place
    pio run -e robot_clasp -t upload  + leg servos that lower the wheels onto the ball before balancing

    IMU (1 kHz, INT1-paced) -> tilt -> balanceCommand() --\
                                                          +-> wheelCommands(): mix() per wheel, + yaw damping,
    ESP-NOW joystick (nx, ny) -> user command ------------/   x wheel-size scale -> slew -> MotorDriver x3
    Supervisor: IMU fresh, not fallen over, joystick fresh.  Arming: button -> (legs down) -> balancing.

  Pins: include/motor_config.h (motors, encoders), include/imu_pins.h (IMU), include/robot_config.h (leg servos).
  Tunables: include/robot_config.h.

  Using it:
    Power on: S3 (USB) first, then the battery. Keep the robot STILL for ~1 s while the gyro calibrates.
    Joystick button, short press: start balancing (robot on the ball, within ARM_MAX_TILT_DEG of upright).
      clasp build: the legs first lower one at a time, then balancing starts. Press again: motors off, legs stay
      down. Hold the button 1 s while stopped: legs rise one at a time.
    Falling past maxTiltDeg always cuts the motors; stand it back up and press again.
    A lost joystick only stops the user input; the robot keeps balancing. Serial '0' is the remote stop.

  Serial keys (115200):
    0 stop (motors off)   1 = button press   m Fixed/Priority budget   h help
    f b l r  direction test, disarmed only: push forward/back/left/right at DIRTEST_CMD for DIRTEST_MS
    y        direction test: spin (yaw) at +DIRTEST_CMD (tangential wheels only)
    d u      clasp build: lower / raise the legs without balancing
  Log, 20 Hz:
    <state> fwd=<deg> right=<deg> cmd=<m1,m2,m3> mm/s=<m1,m2,m3> joy=<nx,ny|stale> [legs=<0..1 x3>]

  First bring-up, in order:
    1. motor_test, motors_all, imu_monitor pass (see motor_config.h / robot_config.h comments).
    2. RECEIVER_MAC in include/joystick_packet.h = the MAC this firmware prints at boot; reflash the controller.
    3. Robot held upright, wheels just touching the ball: tilt it by hand, the log's cmd should follow the lean.
    4. f/b/l/r keys with the robot held on the ball: the ball must roll the named way (else WHEEL_DRIVE_FLIP).
    5. Spot it by hand, press the button, raise kp (then kd) in robot_config.h until it holds itself up.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_mac.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "ICM42688.h"
#include "MotorDriver.h"
#include "QuadEncoder.h"
#include "arming.h"
#include "control.h"
#include "drive.h"
#include "encoder_math.h"
#include "imu_pins.h"
#include "joystick_packet.h"
#include "motor_config.h"
#include "robot_config.h"
#include "tilt.h"

#ifndef ROBOT_CLASP
#define ROBOT_CLASP 0
#endif
#if ROBOT_CLASP
#include "LegServos.h"
#include "leg_report.h"
#endif

using namespace balance;

// ---- joystick (ESP-NOW callback runs in the Wi-Fi task) ----------------------------------------------------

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

// ---- hardware ------------------------------------------------------------------------------------------------

static icm42688::ICM42688 imu;
static volatile uint32_t  imuEdges = 0;
static void IRAM_ATTR onImuInt() { imuEdges = imuEdges + 1; }

static MotorDriver drv[MOTOR_COUNT];
static QuadEncoder enc[MOTOR_COUNT];
#if ROBOT_CLASP
static LegServos  legs;
static LegTargets legT;  // up/down pulse per leg: from the ball geometry, or the hand-measured fallback
#endif

static void coastAll() { for (auto &d : drv) d.coast(); }

static void halt(const char *why) {
  coastAll();
#if ROBOT_CLASP
  legs.releaseAll();
#endif
  Serial.printf("FATAL: %s - motors off\n", why);
  while (true) delay(1000);
}

// ---- control state -------------------------------------------------------------------------------------------

static GyroBiasEstimator biasCal(1000, 0.5f);
static TiltEstimator     tiltEst(TILT_TAU_SEC);
static Supervisor        supervisor(supervisorConfig());
static Arming            arming(armingConfig(ROBOT_CLASP));
static Budget            budgetCfg = budget();
static WheelGeom         geom[MOTOR_COUNT];
static float             slewed[MOTOR_COUNT] = {};  // command actually sent to each motor
static Tilt              tilt;
static float             yawRateDps = 0;
static uint32_t          lastEdgeSeen = 0, lastReadUs = 0;

// Direction test (serial f/b/l/r/y): runs only while disarmed and the supervisor is happy.
static Vec2     testVec;
static float    testYaw = 0;
static uint32_t testUntilMs = 0;
static bool     testActive = false;

static void startTest(Vec2 v, float yaw, const char *what) {
  if (arming.state() != Arming::Disarmed) { Serial.println("direction test: only while stopped"); return; }
  if (!supervisor.motorsEnabled()) {
    Serial.printf("direction test refused: %s\n", Supervisor::reasonName(supervisor.reason()));
    return;
  }
  testVec = v;
  testYaw = yaw;
  testUntilMs = millis() + DIRTEST_MS;
  testActive = true;
  Serial.printf("direction test: %s for %lu ms\n", what, (unsigned long)DIRTEST_MS);
}

static void help() {
  Serial.println("keys: 0 stop | 1 button | m budget | f b l r y direction test"
#if ROBOT_CLASP
                 " | d u legs down/up"
#endif
                 " | h help");
}

static void handleKeys(const ArmingInputs &in) {
  while (Serial.available()) {
    switch (Serial.read()) {
      case '0': arming.kill(); testActive = false; Serial.println("STOP (serial)"); break;
      case '1': arming.requestToggle(in); break;
      case 'm':
        budgetCfg.mode = budgetCfg.mode == Budget::Fixed ? Budget::Priority : Budget::Fixed;
        Serial.printf("budget mode: %s\n", budgetCfg.mode == Budget::Fixed ? "Fixed" : "Priority");
        break;
      case 'f': startTest({0, DIRTEST_CMD}, 0, "push FORWARD"); break;
      case 'b': startTest({0, -DIRTEST_CMD}, 0, "push BACK"); break;
      case 'l': startTest({-DIRTEST_CMD, 0}, 0, "push LEFT"); break;
      case 'r': startTest({DIRTEST_CMD, 0}, 0, "push RIGHT"); break;
      case 'y':
        if (WHEELS_PUSH_RADIALLY) Serial.println("y: radial wheels can't spin the robot (WHEELS_PUSH_RADIALLY)");
        else                      startTest({}, DIRTEST_CMD, "SPIN (+yaw)");
        break;
      case 'd': arming.requestLower(in); break;
      case 'u': arming.requestRaise(in.nowMs); break;
      case 'h': case '?': help(); break;
    }
  }
}

// ---- setup -----------------------------------------------------------------------------------------------------

void setup() {
  // Motors first: every bridge coasting before anything else can take time or fail.
  for (int i = 0; i < MOTOR_COUNT; i++)
    if (!drv[i].begin(MOTORS[i].in1, MOTORS[i].in2, MOTORS[i].motorReverse, MOTOR_PWM_HZ, MOTOR_PWM_BITS)) {
      Serial.begin(115200);
      halt("motor PWM setup failed");
    }

  Serial.setTxBufferSize(1024);  // logging must never stall the control loop
  Serial.begin(115200);
  delay(300);
  Serial.printf("\nrobot: 3-motor ballbot%s\n", ROBOT_CLASP ? " + leg servos (clasp)" : " (fixed legs)");

  for (int i = 0; i < MOTOR_COUNT; i++)
    if (!enc[i].begin(MOTORS[i].encA, MOTORS[i].encB, MOTORS[i].encReverse))
      Serial.printf("WARNING: encoder setup failed for %s (speeds in the log will read 0)\n", MOTORS[i].name);
  wheelGeometry(geom);
  for (int i = 0; i < MOTOR_COUNT; i++)
    Serial.printf("  %-10s drive angle %5.0f deg, size scale %.2f\n", MOTORS[i].name, geom[i].driveAngleDeg,
                  geom[i].sizeScale);

#if ROBOT_CLASP
  if (!legs.begin(LEG_SERVO_PINS, LEG_SERVO_MIN_US, LEG_SERVO_MAX_US)) halt("leg servo (MCPWM) setup failed");
  legT = legTargets();
  printLegTargets(legT);
#endif

  if (!imuMount().valid()) halt("imuMount() in robot_config.h is not a valid axis mapping");
  if (imu.detect({IMU_PIN_SCL, IMU_PIN_SDA, IMU_PIN_SDO, IMU_PIN_CS}) == icm42688::Bus::None)
    halt("IMU not found (check SDA 1 / SCL 2 wiring, then run imu_monitor)");
  imu.softReset();
  imu.configure();
  pinMode(IMU_PIN_INT1, INPUT_PULLDOWN);
  attachInterrupt(digitalPinToInterrupt(IMU_PIN_INT1), onImuInt, RISING);

  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) halt("ESP-NOW init failed");
  esp_now_register_recv_cb(onReceive);
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_WIFI_STA);  // WiFi.macAddress() reads 00:00:.. until the radio has fully started
  Serial.printf("ESP-NOW channel %d, MAC %02X:%02X:%02X:%02X:%02X:%02X (= RECEIVER_MAC in joystick_packet.h)\n",
                ESPNOW_CHANNEL, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

  help();
  Serial.println("calibrating gyro: keep the robot STILL...");
  lastReadUs = micros();
}

// ---- loop --------------------------------------------------------------------------------------------------------

static void driveMotors(uint32_t nowMs, float dt) {
  float target[MOTOR_COUNT] = {};
  bool run = false;

  if (testActive && (arming.state() != Arming::Disarmed || !supervisor.motorsEnabled() ||
                     (int32_t)(nowMs - testUntilMs) >= 0)) {
    testActive = false;
    Serial.println("direction test: done");
  }

  if (arming.motorsOn()) {
    Vec2 balanceCmd = balanceCommand(tilt, balanceGains());
    Vec2 userCmd;
    if (supervisor.userEnabled()) {
      portENTER_CRITICAL(&joyMux);
      userCmd = {joyLatest.nx, joyLatest.ny};
      portEXIT_CRITICAL(&joyMux);
    }
    float yaw = WHEELS_PUSH_RADIALLY ? 0.0f : -KYAW * yawRateDps;  // radial wheels: equal commands only fight
    DriveOutput o = wheelCommands(balanceCmd, userCmd, yaw, geom, budgetCfg);
    for (int i = 0; i < MOTOR_COUNT; i++) target[i] = o.cmd[i];
    run = true;
  } else if (testActive) {
    Budget full;  // the test vector is fed as "balance", so the user budget doesn't shrink it
    DriveOutput o = wheelCommands(testVec, {}, testYaw, geom, full);
    for (int i = 0; i < MOTOR_COUNT; i++) target[i] = o.cmd[i];
    run = true;
  }

  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!run) { slewed[i] = 0; drv[i].coast(); continue; }
    slewed[i] = motor::slew(slewed[i], target[i], ROBOT_SLEW_PER_SEC * dt);
    drv[i].set(slewed[i] * MOTOR_MAX_CMD);
  }
}

#if ROBOT_CLASP
static void driveLegs() {
  if (!arming.legsActive()) return;  // never moved yet: servos stay limp (no pulses)
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float p = arming.legPosition(i);
    legs.writeUs(i, legT.upUs[i] + p * (legT.downUs[i] - legT.upUs[i]));
  }
}
#endif

static void logLine(uint32_t nowMs) {
  static uint32_t lastLogMs = 0;
  static int32_t lastCount[MOTOR_COUNT] = {};
  if (nowMs - lastLogMs < 50) return;
  float dt = (nowMs - lastLogMs) * 1e-3f;
  lastLogMs = nowMs;

  float mmS[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) {
    int32_t c = enc[i].count();
    float rpm = motor::rpm(motor::countDelta(c, lastCount[i]), dt, ENC_COUNTS_PER_MOTOR_REV) / MOTOR_GEAR_RATIO;
    lastCount[i] = c;
    mmS[i] = rpm / 60.0f * 3.14159265f * MOTORS[i].wheelDiameterMm;
  }
  char joyStr[24];
  if (supervisor.userEnabled()) {
    float nx, ny;
    portENTER_CRITICAL(&joyMux);
    nx = joyLatest.nx; ny = joyLatest.ny;
    portEXIT_CRITICAL(&joyMux);
    snprintf(joyStr, sizeof joyStr, "%+.2f,%+.2f", nx, ny);
  } else {
    snprintf(joyStr, sizeof joyStr, "stale");
  }
  const char *state = arming.motorsOn() ? "balancing"
                      : testActive      ? "dir-test"
                      : !supervisor.motorsEnabled() ? Supervisor::reasonName(supervisor.reason())
                                                    : Arming::stateName(arming.state());
  Serial.printf("%-10s fwd=%+6.1f right=%+6.1f cmd=%+.2f,%+.2f,%+.2f mm/s=%+4.0f,%+4.0f,%+4.0f joy=%s", state,
                tilt.fwd, tilt.right, slewed[0], slewed[1], slewed[2], mmS[0], mmS[1], mmS[2], joyStr);
#if ROBOT_CLASP
  Serial.printf(" legs=%.2f,%.2f,%.2f", arming.legPosition(0), arming.legPosition(1), arming.legPosition(2));
#endif
  Serial.println();
}

void loop() {
  uint32_t nowMs = millis();

  // Joystick snapshot. The button counts only while packets are fresh (a dropped link = button released).
  bool joyPressed;
  uint32_t joyAt;
  bool joyAny;
  portENTER_CRITICAL(&joyMux);
  joyPressed = joyLatest.pressed; joyAt = joyAtMs; joyAny = joyEver;
  portEXIT_CRITICAL(&joyMux);
  bool joyFresh = joyAny && (uint32_t)(nowMs - joyAt) <= supervisorConfig().joystickTimeoutMs;
  if (joyAny) supervisor.joystickPacket(joyAt);

  ArmingInputs in;
  in.nowMs = nowMs;
  in.button = joyFresh && joyPressed;
  in.calibrated = biasCal.done();
  in.safe = supervisor.motorsEnabled();
  in.upright = sqrtf(tilt.fwd * tilt.fwd + tilt.right * tilt.right) <= ARM_MAX_TILT_DEG;
  handleKeys(in);

  // Pace on the IMU's data-ready pulse (1 kHz); fall back to polling if INT1 stops.
  uint32_t edges = imuEdges;
  uint32_t nowUs = micros();
  if (edges == lastEdgeSeen && nowUs - lastReadUs < 1500) return;
  lastEdgeSeen = edges;

  icm42688::Sample s;
  bool ok = imu.read(s);
  float dt = (nowUs - lastReadUs) * 1e-6f;
  lastReadUs = nowUs;

  if (ok) {
    Vec3 g = imuMount().apply({s.gx, s.gy, s.gz});
    if (!biasCal.done()) {
      biasCal.add(g);
      if (biasCal.done()) {
        Vec3 b = biasCal.bias();
        Serial.printf("gyro bias %+.2f %+.2f %+.2f dps (restarts: %d). Ready: press the button to start.\n", b.x,
                      b.y, b.z, biasCal.restarts());
      }
    } else {
      Vec3 b = biasCal.bias();
      tilt = tiltEst.update(imuMount().apply({s.ax, s.ay, s.az}), {g.x - b.x, g.y - b.y, g.z - b.z}, dt);
      yawRateDps = g.z - b.z;
      supervisor.imuSample(nowMs);
    }
  }
  supervisor.update(nowMs, tilt);
  in.safe = supervisor.motorsEnabled();
  in.calibrated = biasCal.done();
  in.upright = sqrtf(tilt.fwd * tilt.fwd + tilt.right * tilt.right) <= ARM_MAX_TILT_DEG;

  Arming::State before = arming.state();
  arming.update(in);
  if (arming.state() != before)
    Serial.printf("state: %s -> %s\n", Arming::stateName(before), Arming::stateName(arming.state()));
  if (arming.lastRefusal() != Arming::None) {
    Serial.printf("can't start: %s\n", Arming::refusalName(arming.lastRefusal()));
    arming.clearRefusal();
  }

  driveMotors(nowMs, dt);
#if ROBOT_CLASP
  driveLegs();
#endif
  if (biasCal.done()) logLine(nowMs);
}
