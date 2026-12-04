/*
  All-three-motors test: every motor gets the same command at the same time. Wiring: include/motor_config.h.
    pio run -e motors_all -t upload && pio device monitor -e motors_all
  Starts with every motor OFF (coasting). Keys, no Enter needed:
    space / 0   stop all (coast)          b   brake all
    w / s       +10% / -10% command       z   zero all encoder counts
    t           self-test: all three at +40%, coast, then -40%; reports each motor and how evenly they run
    or type a command in percent and press Enter, e.g.  30<Enter>   -30<Enter>
  Commands ramp (MOTOR_SLEW_PER_SEC) and are capped at +-MOTOR_MAX_CMD.
  Output (5 Hz while anything moves): command, then per motor its output-shaft RPM and wheel surface speed.
  This is open loop (same power to every wheel), so the 80 mm front wheel's surface runs ~1.7x faster.
  Direction check (robot lifted): the wheels roll radially, so at +cmd the bottom of every wheel must move the same
  way (all toward the centre, or all away from it). Flip motorReverse in motor_config.h for any that doesn't.
  Never run this with the wheels on the ball: three radial wheels at the same command fight each other.
*/
#include <Arduino.h>
#include "MotorDriver.h"
#include "QuadEncoder.h"
#include "motor_config.h"
#include "leg_servo_pins.h"

static MotorDriver drv[MOTOR_COUNT];
static QuadEncoder enc[MOTOR_COUNT];
static float target = 0, cmd = 0;
static bool  braking = false;
static char  numBuf[6];
static int   numLen = 0;

static float outRpm(int32_t counts, float dtSec) {
  return motor::rpm(counts, dtSec, ENC_COUNTS_PER_MOTOR_REV) / MOTOR_GEAR_RATIO;
}
static float surfaceMmS(int i, float outputRpm) { return outputRpm / 60.0f * 3.14159265f * MOTORS[i].wheelDiameterMm; }

static void driveUpdate() {
  static uint32_t lastUs = micros();
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (braking) {
    cmd = 0;
    for (auto &d : drv) d.brake();
    return;
  }
  cmd = motor::slew(cmd, target, MOTOR_SLEW_PER_SEC * dt);
  for (auto &d : drv) {
    if (cmd == 0) d.coast();
    else          d.set(cmd, motor::Decay::Slow);
  }
}

static void setTarget(float t) {
  braking = false;
  target = constrain(t, -MOTOR_MAX_CMD, MOTOR_MAX_CMD);
  Serial.printf("ALL target %+.0f%%\n", target * 100);
}

static void stop(bool brake) {
  target = 0;
  cmd = 0;
  braking = brake;
  driveUpdate();
  Serial.println(brake ? "BRAKE all" : "STOP all (coast)");
}

// Runs all motors at `c` for `ms`; fills counts moved per motor. Returns false if aborted by a key press.
static bool runFor(float c, uint32_t ms, int32_t moved[MOTOR_COUNT]) {
  setTarget(c);
  int32_t start[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) start[i] = enc[i].count();
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); stop(false); return false; }
    driveUpdate();
    delay(1);
  }
  for (int i = 0; i < MOTOR_COUNT; i++) moved[i] = motor::countDelta(enc[i].count(), start[i]);
  return true;
}

static void selfTest() {
  const float c = fminf(0.4f, MOTOR_MAX_CMD);
  Serial.printf("\nSELF-TEST all motors: %+.0f%% for 1500 ms, coast, then %+.0f%%. Any key aborts.\n", c * 100, -c * 100);
  stop(false);
  delay(500);
  int32_t ramp[MOTOR_COUNT], fwd[MOTOR_COUNT], rev[MOTOR_COUNT];
  if (!runFor(c, 500, ramp) || !runFor(c, 1000, fwd)) return;  // measure over the last second, after the ramp
  stop(false);
  delay(1000);
  if (!runFor(-c, 500, ramp) || !runFor(-c, 1000, rev)) return;
  stop(false);

  bool allPass = true;
  float fwdRpm[MOTOR_COUNT];
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float f = outRpm(fwd[i], 1.0f), r = outRpm(rev[i], 1.0f);
    fwdRpm[i] = f;
    const int32_t minCounts = ENC_COUNTS_PER_MOTOR_REV * 5;
    const char *verdict = "PASS";
    if (labs(fwd[i]) < minCounts || labs(rev[i]) < minCounts) verdict = "FAIL: little/no encoder counts";
    else if (fwd[i] < 0 && rev[i] > 0)                         verdict = "FAIL: counts backwards (flip encReverse)";
    else if ((fwd[i] > 0) == (rev[i] > 0))                     verdict = "FAIL: same sign both ways (IN1/IN2 or encoder)";
    if (verdict[0] == 'F') allPass = false;
    Serial.printf("  %-10s out %+6.1f / %+6.1f RPM   surface %+4.0f / %+4.0f mm/s   %s\n", MOTORS[i].name, f, r,
                  surfaceMmS(i, f), surfaceMmS(i, r), verdict);
  }
  float lo = 1e9f, hi = 0;
  for (int i = 0; i < MOTOR_COUNT; i++) { lo = fminf(lo, fabsf(fwdRpm[i])); hi = fmaxf(hi, fabsf(fwdRpm[i])); }
  Serial.printf("%s; output RPM spread %.0f%% (same power to each wheel)\n", allPass ? "ALL PASS" : "SOME FAILED",
                hi > 0 ? (hi - lo) / hi * 100 : 0);
}

static void handleKey(char c) {
  if (c == '-' || (c >= '0' && c <= '9' && (numLen > 0 || c != '0'))) {
    if (numLen < 5) numBuf[numLen++] = c;
    return;
  }
  if (c == '\r' || c == '\n') {
    if (numLen == 0) return;
    numBuf[numLen] = 0;
    numLen = 0;
    setTarget(atoi(numBuf) / 100.0f);
    return;
  }
  numLen = 0;
  switch (c) {
    case ' ': case '0': stop(false); break;
    case 'b': stop(true); break;
    case 'w': setTarget(target + 0.1f); break;
    case 's': setTarget(target - 0.1f); break;
    case 'z': for (auto &e : enc) e.reset(); Serial.println("encoders zeroed"); break;
    case 't': selfTest(); break;
    case 'h': case '?':
      Serial.println("keys: space/0 stop | b brake | w/s +-10% | 30<Enter> | t self-test | z zero");
      break;
  }
}

void setup() {
  holdLegServoSignalsLow();  // first: powered servos must never see a floating signal pin
  Serial.begin(115200);
  delay(500);
  Serial.println("\nmotors_all: every motor gets the same command");
  // All bridges to coast before anything else, so no motor twitches at boot.
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!drv[i].begin(MOTORS[i].in1, MOTORS[i].in2, MOTORS[i].motorReverse, MOTOR_PWM_HZ, MOTOR_PWM_BITS)) {
      Serial.printf("ERROR: PWM setup failed for %s - halting with every motor off\n", MOTORS[i].name);
      while (true) delay(1000);  // begin() leaves every attached pin low: all motors coast
    }
  }
  for (int i = 0; i < MOTOR_COUNT; i++) {
    bool ok = enc[i].begin(MOTORS[i].encA, MOTORS[i].encB, MOTORS[i].encReverse);
    Serial.printf("  %-10s IN1 GPIO%-2d IN2 GPIO%-2d  encoder A GPIO%-2d B GPIO%-2d  %3.0f mm wheel  %s\n",
                  MOTORS[i].name, MOTORS[i].in1, MOTORS[i].in2, MOTORS[i].encA, MOTORS[i].encB,
                  MOTORS[i].wheelDiameterMm, ok ? "" : "ENCODER SETUP FAILED");
  }
  Serial.println("All motors OFF. keys: space/0 stop | b brake | w/s +-10% | 30<Enter> | t self-test | z zero");
}

void loop() {
  while (Serial.available()) handleKey(Serial.read());
  driveUpdate();

  static uint32_t lastMs = 0;
  static int32_t last[MOTOR_COUNT] = {};
  uint32_t now = millis();
  if (now - lastMs < 200) return;
  float dt = (now - lastMs) * 1e-3f;
  lastMs = now;

  int32_t d[MOTOR_COUNT];
  bool moving = cmd != 0;
  for (int i = 0; i < MOTOR_COUNT; i++) {
    int32_t c = enc[i].count();
    d[i] = motor::countDelta(c, last[i]);
    last[i] = c;
    if (d[i] != 0) moving = true;
  }
  static bool wasMoving = false;
  if (!moving && !wasMoving) return;  // quiet while everything is still
  wasMoving = moving;

  Serial.printf("cmd:%+4.0f%%", cmd * 100);
  for (int i = 0; i < MOTOR_COUNT; i++) {
    float o = outRpm(d[i], dt);
    Serial.printf(" | M%d %+6.1f rpm %+4.0f mm/s", i + 1, o, surfaceMmS(i, o));
  }
  Serial.println();
}
