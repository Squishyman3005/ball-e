/*
  Robot firmware (ESP32-S3): IMU + joystick -> PD balance -> three omni-wheel motors.
    pio run -e robot -t upload        legs fixed in place
    pio run -e robot_clasp -t upload  + leg servos that lower the wheels onto the ball before balancing

    IMU (1 kHz, INT1-paced) -> tilt -> balanceCommand() --\
                                                          +-> wheelCommands(): mix() per wheel,
    ESP-NOW joystick (nx, ny) -> user command ------------/   x wheel-size scale -> slew -> MotorDriver x3
    Supervisor: IMU fresh, not fallen over, joystick fresh.  Arming: button -> (legs down) -> balancing.

  Pins: include/motor_config.h (motors, encoders), include/imu_pins.h (IMU), include/robot_config.h (leg servos).
  Tunables: include/robot_config.h.

  Using it:
    Power on: S3 (USB) first, then the battery. Keep the robot STILL for ~1 s while the gyro calibrates.
    Joystick button, short press: start balancing (robot on the ball, within ARM_MAX_TILT_DEG of upright).
      clasp build: start sequence: the legs stow (3, 2, 1), the gyro recalibrates (hold the robot STILL ~1 s), the
      legs lower one at a time, then balancing starts. Press during the sequence: cancel. Press while balancing:
      motors off, legs stay down. Hold the button 1 s while stopped: legs rise one at a time.
    Falling past maxTiltDeg always cuts the motors; stand it back up and press again.
    A lost joystick only stops the user input; the robot keeps balancing. Serial '0' is the remote stop.

  Serial keys (115200):
    0 stop (motors off)   1 = button press   m Fixed/Priority budget   h help
    c        recalibrate the gyro (disarmed; keep it still)
    s        clasp build: stow the legs (3, 2, 1), then recalibrate. Run after every flash/boot, before balancing
    f b l r  direction test, disarmed only: push forward/back/left/right at the test power for DIRTEST_MS
             (mixed and deadband-compensated like balancing, but NOT capped by MOTOR_CMD_RANGE)
    4 5 6    wheel test, disarmed only: M1/M2/M3 alone forward at the test power for DIRTEST_MS (no mixing,
    $ % ^    no deadband compensation); shifted = backward
    p P / k K / v V   live gain tuning: kp / kd / kv up / down 10% (until reset; copy keepers to robot_config.h)
    o O      kp boost stronger / weaker (the lean where kp doubles, -/+ 10%)
    g        print the live gains
    + -      test power for both, 10% steps (starts at DIRTEST_CMD)
    d u      clasp build: lower / raise the legs without balancing
  Log, 20 Hz:
    <state> fwd=<deg> right=<deg> cmd=<m1,m2,m3> mm/s=<m1,m2,m3> joy=<nx,ny|stale> [legs=<0..1 x3> press=<+deg x3>]
    vel=<right,fwd>    (press = the effort press each leg is adding right now)
      vel = the ball's rolling velocity (mm/s) from the wheel encoders; drift = vel smoothed, fed back through kv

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
static uint32_t          lastEdgeSeen = 0, lastReadUs = 0;
static bool              calibPaused = false;  // gyro calibration waits (legs still stowing)

// Serial 'c': throw the gyro bias away and measure it again (disarmed only; keep the robot still).
static void recalibrate(const char *why) {
  biasCal = GyroBiasEstimator(1000, 0.5f);
  tiltEst.reset();
  Serial.printf("%s: calibrating gyro, keep the robot STILL...\n", why);
}

#if ROBOT_CLASP
// Serial 's': stow the legs, then recalibrate. The servos keep holding wherever they were without pulses, so after a
// boot a leg may still be down; this sends each leg straight to its up pulse (leg 3, 2, 1, STOW_STEP_MS apart), waits
// STOW_SETTLE_MS, then starts the calibration. Arming is impossible meanwhile (the gyro isn't calibrated).
static bool     stowing = false;
static uint32_t stowAtMs = 0;
// Start sequence (ArmingConfig::stowFirst): a start press (button / serial '1') stows, recalibrates, then lowers the
// legs and balances. Another press while it runs cancels it (the stow itself finishes: legs up is safe).
static bool     startSeq = false;

static void startStow(uint32_t nowMs, bool thenBalance) {
  startSeq = thenBalance;
  if (stowing) return;
  stowing = true;
  stowAtMs = nowMs;
  calibPaused = true;
  biasCal = GyroBiasEstimator(1000, 0.5f);  // not calibrated until the legs are up and still
  Serial.printf("stow: raising legs 3, 2, 1, then calibrating the gyro%s\n",
                thenBalance ? ", then lowering and balancing (press again to cancel)" : "");
}
#endif

// Direction test (serial f/b/l/r) and wheel test (4 5 6, $ % ^): run only while disarmed and the supervisor is
// happy, for DIRTEST_MS.
static Vec2     testVec;
static int      testWheel = -1;          // wheel test: the one motor driven, -1 = direction test
static float    testWheelCmd = 0;
static float    testPower = DIRTEST_CMD; // + / - keys: direction and wheel tests
static uint32_t testUntilMs = 0;
static bool     testActive = false;

static bool testAllowed() {
  if (arming.state() != Arming::Disarmed) { Serial.println("direction test: only while stopped"); return false; }
  if (!supervisor.motorsEnabled()) {
    Serial.printf("direction test refused: %s\n", Supervisor::reasonName(supervisor.reason()));
    return false;
  }
  return true;
}

static void startTest(Vec2 v, const char *what) {
  if (!testAllowed()) return;
  testVec = v;
  testWheel = -1;
  testUntilMs = millis() + DIRTEST_MS;
  testActive = true;
  Serial.printf("direction test: %s for %lu ms\n", what, (unsigned long)DIRTEST_MS);
}

// Per-motor command range (robot_config.h MOTOR_CMD_RANGE).
static float limitCmd(int i, float c) { return fminf(fmaxf(c, MOTOR_CMD_RANGE[i][0]), MOTOR_CMD_RANGE[i][1]); }

// Balance gains, live-tunable over serial (p P k K v V); start from robot_config.h on every boot.
static BalanceGains gains = balanceGains();

static void printGains() {
  Serial.printf("gains: kp %.4f (1/%.2f)  kd %.4f  kv %.5f  kp boost: double at %.1f deg\n", gains.kp,
                gains.kp > 0 ? 1.0f / gains.kp : 0.0f, gains.kd, gains.kv, gains.kpBoostDeg);
}

static void startWheelTest(int wheel, float sign) {
  if (!testAllowed()) return;
  testWheel = wheel;
  testWheelCmd = sign * testPower;
  testUntilMs = millis() + DIRTEST_MS;
  testActive = true;
  Serial.printf("direction test: wheel %s alone at %+.0f%% for %lu ms\n", MOTORS[wheel].name, testWheelCmd * 100,
                (unsigned long)DIRTEST_MS);
}

static void help() {
  Serial.println("keys: 0 stop | 1 button | m budget | f b l r direction test | 4 5 6 / $ % ^ wheel test, + - power"
                 " | p P k K v V o O gains +-10%, g show | c recalibrate gyro"
#if ROBOT_CLASP
                 " | d u legs down/up, s stow legs + recalibrate"
#endif
                 " | h help");
}

static void handleKeys(const ArmingInputs &in) {
  while (Serial.available()) {
    switch (Serial.read()) {
      case '0':
        arming.kill();
        testActive = false;
#if ROBOT_CLASP
        startSeq = false;
#endif
        Serial.println("STOP (serial)");
        break;
      case '1': arming.requestToggle(in); break;
      case 'm':
        budgetCfg.mode = budgetCfg.mode == Budget::Fixed ? Budget::Priority : Budget::Fixed;
        Serial.printf("budget mode: %s\n", budgetCfg.mode == Budget::Fixed ? "Fixed" : "Priority");
        break;
      case 'f': startTest({0, testPower}, "push FORWARD"); break;
      case 'b': startTest({0, -testPower}, "push BACK"); break;
      case 'l': startTest({-testPower, 0}, "push LEFT"); break;
      case 'r': startTest({testPower, 0}, "push RIGHT"); break;
      case '4': startWheelTest(0, +1); break;
      case '5': startWheelTest(1, +1); break;
      case '6': startWheelTest(2, +1); break;
      case '$': startWheelTest(0, -1); break;
      case '%': startWheelTest(1, -1); break;
      case '^': startWheelTest(2, -1); break;
      case '+': case '=':
        testPower = fminf(testPower + 0.1f, 1.0f);
        Serial.printf("test power %.0f%%\n", testPower * 100);
        break;
      case '-': case '_':
        testPower = fmaxf(testPower - 0.1f, 0.1f);
        Serial.printf("test power %.0f%%\n", testPower * 100);
        break;
#if ROBOT_CLASP
      case 'd': if (!stowing) arming.requestLower(in); break;
      case 'u': if (!stowing) arming.requestRaise(in.nowMs); break;
      case 's':
        if (arming.state() != Arming::Disarmed || testActive) { Serial.println("stow: only while stopped"); break; }
        if (stowing) break;
        startStow(in.nowMs, false);
        break;
#endif
      case 'c':
        if (arming.state() != Arming::Disarmed || testActive) { Serial.println("calibrate: only while stopped"); break; }
#if ROBOT_CLASP
        if (stowing) break;
#endif
        recalibrate("recalibrate");
        break;
      case 'p': gains.kp *= 1.1f; printGains(); break;
      case 'P': gains.kp /= 1.1f; printGains(); break;
      case 'k': gains.kd *= 1.1f; printGains(); break;
      case 'K': gains.kd /= 1.1f; printGains(); break;
      case 'v': gains.kv *= 1.1f; printGains(); break;
      case 'V': gains.kv /= 1.1f; printGains(); break;
      case 'o': gains.kpBoostDeg /= 1.1f; printGains(); break;  // stronger boost (doubles at a smaller lean)
      case 'O': gains.kpBoostDeg *= 1.1f; printGains(); break;  // weaker boost
      case 'g': printGains(); break;
      case 'h': case '?': help(); break;
    }
  }
}

// ---- setup -----------------------------------------------------------------------------------------------------

void setup() {
  holdLegServoSignalsLow();  // first: powered servos must never see a floating signal pin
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

// Wheel surface speeds (mm/s, + = a +command's direction), every 20 ms with a light low-pass, for the log; and the
// ball's drift velocity (ballVelocity() low-passed over DRIFT_FILTER_SEC) for the kv term of the balance law.
static float wheelMmS[MOTOR_COUNT] = {};
static Vec2  driftVel;

static void updateWheelSpeeds(uint32_t nowMs) {
  static uint32_t lastMs = 0;
  static int32_t lastCount[MOTOR_COUNT] = {};
  if (nowMs - lastMs < 20) return;
  float dt = (nowMs - lastMs) * 1e-3f;
  lastMs = nowMs;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    int32_t c = enc[i].count();
    float rpm = motor::rpm(motor::countDelta(c, lastCount[i]), dt, ENC_COUNTS_PER_MOTOR_REV) / MOTOR_GEAR_RATIO;
    lastCount[i] = c;
    float mmS = rpm / 60.0f * 3.14159265f * MOTORS[i].wheelDiameterMm;
    wheelMmS[i] += 0.5f * (mmS - wheelMmS[i]);
  }
  // A slipping wheel makes the plain estimate fiction (M2 spinning at 450 mm/s on a still ball read as ~300 mm/s of
  // drift, which kv answered by pushing harder the same way: more slip), so the slipping wheel is left out.
  Vec2 v = ballVelocitySlipSafe(wheelMmS, geom, DRIFT_SLIP_MM_S);
  float a = fminf(dt / DRIFT_FILTER_SEC, 1.0f);
  driftVel.x += a * (v.x - driftVel.x);
  driftVel.y += a * (v.y - driftVel.y);
}

static void driveMotors(uint32_t nowMs, float dt) {
  float target[MOTOR_COUNT] = {};
  bool run = false;

  if (testActive && (arming.state() != Arming::Disarmed || !supervisor.motorsEnabled() ||
                     (int32_t)(nowMs - testUntilMs) >= 0)) {
    testActive = false;
    Serial.println("direction test: done");
  }

  if (arming.motorsOn()) {
    Vec2 balanceCmd = balanceCommand(tilt, gains, driftVel);
    Vec2 userCmd;
    if (supervisor.userEnabled()) {
      portENTER_CRITICAL(&joyMux);
      userCmd = {joyLatest.nx, joyLatest.ny};
      portEXIT_CRITICAL(&joyMux);
    }
    DriveOutput o = wheelCommands(balanceCmd, userCmd, geom, budgetCfg);
    for (int i = 0; i < MOTOR_COUNT; i++) target[i] = limitCmd(i, motor::deadbandComp(o.cmd[i], MOTOR_MIN_CMD, MOTOR_MIN_CMD_RAMP));
    run = true;
  } else if (testActive && testWheel >= 0) {
    for (int i = 0; i < MOTOR_COUNT; i++) target[i] = i == testWheel ? testWheelCmd : 0;
    run = true;
  } else if (testActive) {
    Budget full;  // the test vector is fed as "balance", so the user budget doesn't shrink it
    DriveOutput o = wheelCommands(testVec, {}, geom, full);
    // Not capped: the direction tests measure where each wheel's grip runs out.
    for (int i = 0; i < MOTOR_COUNT; i++) target[i] = motor::deadbandComp(o.cmd[i], MOTOR_MIN_CMD, MOTOR_MIN_CMD_RAMP);
    run = true;
  }

  // Each wheel ramps on its own. Ramping all three together (keeps their ratios exactly) was tried 2026-12-02: the
  // wheel with the biggest change, usually one crossing zero through the MOTOR_MIN_CMD step, held the others back,
  // so the robot caught leans late and the effort press (which follows slewed[]) pressed less.
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!run) { slewed[i] = 0; drv[i].coast(); continue; }
    slewed[i] = motor::slew(slewed[i], target[i], ROBOT_SLEW_PER_SEC * dt);
    // Zero command = coast, not the slow-decay brake: a braked geared motor locks its wheel and the ball with it,
    // so the other wheels would have to fight it.
    if (slewed[i] == 0) drv[i].coast();
    else                drv[i].set(slewed[i] * MOTOR_MAX_CMD);
  }
}

#if ROBOT_CLASP
static float legExtraDeg[MOTOR_COUNT] = {};  // current effort press per leg, for the log

static void driveLegs(uint32_t nowMs) {
  if (stowing) {
    uint32_t t = nowMs - stowAtMs;
    for (int k = 0; k < MOTOR_COUNT; k++) {
      int i = MOTOR_COUNT - 1 - k;
      if (t >= k * STOW_STEP_MS) legs.writeUs(i, legT.upUs[i]);
    }
    if (t >= MOTOR_COUNT * STOW_STEP_MS + STOW_SETTLE_MS) {
      stowing = false;
      arming.markStowed();
      calibPaused = false;
      recalibrate("legs stowed");
    }
    return;
  }
  if (!arming.legsActive()) return;  // never moved yet: no pulses (the servos hold wherever they are)
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float p = arming.legPosition(i);
    float us = legT.upUs[i] + p * (legT.downUs[i] - legT.upUs[i]);
    // Effort press: fully down, press harder while this leg's wheel drives hard (robot_config.h).
    if (p >= 1.0f && legT.fromGeometry && legT.downDeg[i] != legT.upDeg[i]) {
      float effort = LEG_EFFORT_PRESS_FORWARD_ONLY ? fmaxf(slewed[i], 0.0f) : slewed[i];
      float extraDeg = balance::effortPressDeg(effort, LEG_EFFORT_PRESS_START, LEG_EFFORT_PRESS_MAX_DEG[i],
                                               LEG_EFFORT_PRESS_EXP);
      us += extraDeg * (legT.downUs[i] - legT.upUs[i]) / (legT.downDeg[i] - legT.upDeg[i]);
      legExtraDeg[i] = extraDeg;
    } else {
      legExtraDeg[i] = 0;
    }
    legs.writeUs(i, us);
  }
}
#endif

// Audible "gyro calibrated" cue for when nobody is watching the serial log: every motor buzzes at 400 Hz for
// 0.15 s. The direction flips every 1.25 ms at low power, far too fast for a wheel to actually turn. Runs once at
// boot, before anything can be armed.
static void readyChirp() {
  for (int k = 0; k < 60; k++) {
    for (auto &d : drv) d.set(0.3f);
    delayMicroseconds(1250);
    for (auto &d : drv) d.set(-0.3f);
    delayMicroseconds(1250);
  }
  for (auto &d : drv) d.coast();
}

static void logLine(uint32_t nowMs) {
  static uint32_t lastLogMs = 0;
  if (nowMs - lastLogMs < 50) return;
  lastLogMs = nowMs;
  const float *mmS = wheelMmS;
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
  Serial.printf(" legs=%.2f,%.2f,%.2f press=%+.1f,%+.1f,%+.1f", arming.legPosition(0), arming.legPosition(1),
                arming.legPosition(2), legExtraDeg[0], legExtraDeg[1], legExtraDeg[2]);
#endif
  Vec2 vel = ballVelocitySlipSafe(wheelMmS, geom, DRIFT_SLIP_MM_S);
  Serial.printf(" vel=%+.0f,%+.0f drift=%+.0f,%+.0f\n", vel.x, vel.y, driftVel.x, driftVel.y);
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
      if (!calibPaused) biasCal.add(g);
      if (biasCal.done()) {
        Vec3 b = biasCal.bias();
        Serial.printf("gyro bias %+.2f %+.2f %+.2f dps (restarts: %d). Ready: press the button to start.\n", b.x,
                      b.y, b.z, biasCal.restarts());
        readyChirp();
      }
    } else {
      Vec3 b = biasCal.bias();
      tilt = tiltEst.update(imuMount().apply({s.ax, s.ay, s.az}), {g.x - b.x, g.y - b.y, g.z - b.z}, dt);
      tilt.fwd -= TILT_TRIM_FWD_DEG;      // relative to the balance point (robot_config.h)
      tilt.right -= TILT_TRIM_RIGHT_DEG;
      supervisor.imuSample(nowMs);
    }
  }
  supervisor.update(nowMs, tilt);
  in.safe = supervisor.motorsEnabled();
  in.calibrated = biasCal.done();
  in.upright = sqrtf(tilt.fwd * tilt.fwd + tilt.right * tilt.right) <= ARM_MAX_TILT_DEG;

  Arming::State before = arming.state();
  arming.update(in);
#if ROBOT_CLASP
  if (arming.takeStartRequest()) {
    if (startSeq) {
      startSeq = false;
      Serial.println("start: cancelled");
    } else if (testActive) {
      Serial.println("start: not during a direction test");
    } else {
      startStow(nowMs, true);
    }
  }
  // Stowed and calibrated, and the supervisor has fresh tilt again (it saw no IMU samples while calibrating).
  if (startSeq && !stowing && biasCal.done() && supervisor.motorsEnabled()) {
    startSeq = false;
    in.calibrated = true;
    arming.startLowering(in);
  }
#endif
  if (arming.state() != before)
    Serial.printf("state: %s -> %s\n", Arming::stateName(before), Arming::stateName(arming.state()));
  if (arming.lastRefusal() != Arming::None) {
    Serial.printf("can't start: %s\n", Arming::refusalName(arming.lastRefusal()));
    arming.clearRefusal();
  }

  updateWheelSpeeds(nowMs);
  driveMotors(nowMs, dt);
#if ROBOT_CLASP
  driveLegs(nowMs);
#endif
  if (biasCal.done()) logLine(nowMs);
}
