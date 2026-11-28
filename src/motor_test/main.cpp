/*
  Test for the three GA25-370 gearmotors + hall encoders on DRV8871s (ESP32-S3). Wiring: include/motor_config.h.
    pio run -e motor_test -t upload && pio device monitor -e motor_test
  One motor is selected at a time (M1 at boot); only that one is ever driven, the others coast.
  Build with -DMOTOR_TEST_ONLY=<1..3> (e.g. the motor2_test environment) to lock the firmware to that one motor:
  'n' is then disabled and no other motor can be driven.
  Starts with every motor OFF (coasting). Keys, no Enter needed:
    n           select the next motor (stops the current one first)
    space / 0   stop (coast)              b   brake
    w / s       +10% / -10% command       m   toggle decay mode (slow = drive/brake, fast = drive/coast)
    t           automatic self-test: forward, then reverse, checks the encoder follows
    z           zero the encoder count    l   show encoder pin levels (wiring check)
    or type a command in percent and press Enter, e.g.  35<Enter>   -60<Enter>
  Commands ramp (MOTOR_SLEW_PER_SEC) and are capped at +-MOTOR_MAX_CMD.
  Output (5 Hz while the motor or encoder moves):
    M#   selected motor         cmd  ramped command (%)     count  encoder total     d  counts in the last 0.2 s
    rpm  motor-shaft RPM        out  output-shaft RPM       mm/s  wheel surface speed   revs  motor revs since 'z'
  Encoder check with the motor off: press z, turn the output shaft exactly one turn by hand; "revs" is then the
  gear ratio.
*/
#include <Arduino.h>
#include "QuadEncoder.h"
#include "motor_config.h"

using motor::Decay;

#ifndef MOTOR_TEST_ONLY
#define MOTOR_TEST_ONLY 0  // 0 = all motors ('n' cycles), 1..MOTOR_COUNT = locked to that motor
#endif
static_assert(MOTOR_TEST_ONLY >= 0 && MOTOR_TEST_ONLY <= MOTOR_COUNT, "MOTOR_TEST_ONLY out of range");

static QuadEncoder enc[MOTOR_COUNT];
static bool  encOk[MOTOR_COUNT];
static int   sel = MOTOR_TEST_ONLY ? MOTOR_TEST_ONLY - 1 : 0;  // selected motor
static float target = 0, cmd = 0;
static bool  braking = false;
static Decay decay = Decay::Slow;
static char  numBuf[6];
static int   numLen = 0;

static const MotorDef &M() { return MOTORS[sel]; }
static QuadEncoder &E() { return enc[sel]; }

static void writeBridge(int i, const motor::BridgeDuty &d) {
  const uint32_t full = 1u << MOTOR_PWM_BITS;  // writing 2^bits holds the pin high for the whole period
  ledcWrite(MOTORS[i].in1, (uint32_t)(d.in1 * full + 0.5f));
  ledcWrite(MOTORS[i].in2, (uint32_t)(d.in2 * full + 0.5f));
}
static void writeBridge(const motor::BridgeDuty &d) { writeBridge(sel, d); }

// Wheel surface speed in mm/s from motor-shaft RPM.
static float surfaceMmS(float motorRpm) { return motorRpm / MOTOR_GEAR_RATIO / 60.0f * 3.14159265f * M().wheelDiameterMm; }

// Updates the outputs from target/cmd/braking. Call often: it applies the ramp.
static void driveUpdate() {
  static uint32_t lastUs = micros();
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (braking) { cmd = 0; writeBridge(motor::brake()); return; }
  cmd = motor::slew(cmd, target, MOTOR_SLEW_PER_SEC * dt);
  // Slow decay at exactly 0 would brake; a stopped test motor should coast so it can be turned by hand.
  if (cmd == 0) writeBridge(motor::coast());
  else          writeBridge(motor::bridge(cmd, decay, M().motorReverse));
}

static void setTarget(float t) {
  braking = false;
  target = constrain(t, -MOTOR_MAX_CMD, MOTOR_MAX_CMD);
  Serial.printf("%s target %+.0f%%  (%s decay)\n", M().name, target * 100, decay == Decay::Slow ? "slow" : "fast");
}

static void stop(bool brake) {
  target = 0;
  if (brake) { braking = true; cmd = 0; }
  else       { braking = false; cmd = 0; }  // stop immediately; the ramp is only for speeding up / reversing
  driveUpdate();
  Serial.println(brake ? "BRAKE" : "STOP (coast)");
}

static void printLevels() {
  Serial.printf("%s encoder pins: A(GPIO%d)=%d  B(GPIO%d)=%d   (turn slowly: both should toggle, out of step)\n",
                M().name, M().encA, E().levelA(), M().encB, E().levelB());
}

// Runs the motor at `c` for `ms` while keeping the ramp and serial stop key working. Returns counts moved,
// or INT32_MIN if aborted by a key press.
static int32_t runFor(float c, uint32_t ms) {
  setTarget(c);
  int32_t start = E().count();
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    if (Serial.available()) { while (Serial.available()) Serial.read(); stop(false); return INT32_MIN; }
    driveUpdate();
    delay(1);
  }
  return motor::countDelta(E().count(), start);
}

static void selfTest() {
  const float c = fminf(0.4f, MOTOR_MAX_CMD);
  const uint32_t runMs = 1500;
  Serial.printf("\nSELF-TEST %s: %+.0f%% for %lu ms, coast, then %+.0f%%. Any key aborts.\n", M().name, c * 100,
                (unsigned long)runMs, -c * 100);
  stop(false);
  delay(500);

  // Measure the speed over the last second of each run (after the ramp).
  int32_t fwdRamp = runFor(c, runMs - 1000);
  if (fwdRamp == INT32_MIN) return;
  int32_t fwd = runFor(c, 1000);
  if (fwd == INT32_MIN) return;
  stop(false);
  delay(1000);
  int32_t revRamp = runFor(-c, runMs - 1000);
  if (revRamp == INT32_MIN) return;
  int32_t rev = runFor(-c, 1000);
  if (rev == INT32_MIN) return;
  stop(false);

  float fwdRpm = motor::rpm(fwd, 1.0f, ENC_COUNTS_PER_MOTOR_REV);
  float revRpm = motor::rpm(rev, 1.0f, ENC_COUNTS_PER_MOTOR_REV);
  Serial.printf("forward: %ld counts/s = %+.0f motor RPM\n", (long)fwd, fwdRpm);
  Serial.printf("reverse: %ld counts/s = %+.0f motor RPM\n", (long)rev, revRpm);
  if (MOTOR_GEAR_RATIO > 0)
    Serial.printf("output shaft: %+.1f / %+.1f RPM = wheel surface %+.0f / %+.0f mm/s (%.0f mm wheel)\n",
                  fwdRpm / MOTOR_GEAR_RATIO, revRpm / MOTOR_GEAR_RATIO, surfaceMmS(fwdRpm), surfaceMmS(revRpm),
                  M().wheelDiameterMm);

  const int32_t minCounts = ENC_COUNTS_PER_MOTOR_REV * 5;  // at least 5 motor revs/s at 40% is a very low bar
  bool fwdMoved = labs(fwd) >= minCounts, revMoved = labs(rev) >= minCounts;
  if (!fwdMoved && !revMoved) {
    Serial.println("FAIL: no encoder counts. Did the motor turn?");
    Serial.printf("  turned:   encoder problem - check encoder 3V3, GND, A->GPIO%d, B->GPIO%d ('l' shows levels)\n",
                  M().encA, M().encB);
    Serial.printf("  didn't:   driver problem - check battery on power +/-, DRV GND -> S3 GND, IN1->GPIO%d, IN2->GPIO%d\n",
                  M().in1, M().in2);
    return;
  }
  if (!fwdMoved || !revMoved) {
    Serial.println("FAIL: only one direction counted. One encoder channel is probably dead or unplugged:");
    printLevels();
    return;
  }
  if ((fwd > 0) == (rev > 0)) {
    Serial.println("FAIL: count runs the same way in both directions -> only one encoder channel works (A or B)");
    return;
  }
  float ratio = fabsf(fwdRpm / revRpm);
  Serial.printf("PASS: motor runs both ways and the encoder follows (fwd/rev speed ratio %.2f)\n", ratio);
  if (fwd < 0) Serial.printf("NOTE: count decreases going forward -> flip encReverse for %s in motor_config.h\n", M().name);
  if (ratio < 0.8f || ratio > 1.25f) Serial.println("NOTE: speeds differ by >20% between directions (gearbox drag?)");
}

static void help() {
  Serial.printf("selected: %s (IN1 %d, IN2 %d, enc %d/%d)%s\n", M().name, M().in1, M().in2, M().encA, M().encB,
                encOk[sel] ? "" : "  ENCODER SETUP FAILED");
  Serial.println("keys: n next motor | space/0 stop | b brake | w/s +-10% | 35<Enter> | m decay | t self-test | z zero | l levels");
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
    case 'm':
      decay = decay == Decay::Slow ? Decay::Fast : Decay::Slow;
      Serial.printf("decay mode: %s\n", decay == Decay::Slow ? "slow (drive/brake)" : "fast (drive/coast)");
      break;
    case 't': selfTest(); break;
    case 'z': E().reset(); Serial.println("encoder zeroed"); break;
    case 'n':
      if (MOTOR_TEST_ONLY) { Serial.printf("locked to %s (MOTOR_TEST_ONLY build)\n", M().name); break; }
      stop(false);
      sel = (sel + 1) % MOTOR_COUNT;
      help();
      break;
    case 'l': printLevels(); break;
    case 'h': case '?': help(); break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  if (MOTOR_TEST_ONLY) Serial.printf("\n*** LOCKED to %s: no other motor can be driven ***", MOTORS[sel].name);
  Serial.printf("\nmotor_test: %d motors, %d counts/motor rev, gear 1:%.1f\n", MOTOR_COUNT, ENC_COUNTS_PER_MOTOR_REV,
                MOTOR_GEAR_RATIO);
  // All bridges to coast before anything else, so no motor twitches at boot.
  for (int i = 0; i < MOTOR_COUNT; i++) {
    if (!ledcAttach(MOTORS[i].in1, MOTOR_PWM_HZ, MOTOR_PWM_BITS) ||
        !ledcAttach(MOTORS[i].in2, MOTOR_PWM_HZ, MOTOR_PWM_BITS)) {
      Serial.printf("ERROR: ledcAttach failed for %s - halting with every motor off\n", MOTORS[i].name);
      for (int j = 0; j < i; j++) writeBridge(j, motor::coast());
      while (true) delay(1000);
    }
    writeBridge(i, motor::coast());
  }
  for (int i = 0; i < MOTOR_COUNT; i++) {
    encOk[i] = enc[i].begin(MOTORS[i].encA, MOTORS[i].encB, MOTORS[i].encReverse);
    Serial.printf("  %-10s IN1 GPIO%-2d IN2 GPIO%-2d  encoder A GPIO%-2d B GPIO%-2d  %3.0f mm wheel  %s\n",
                  MOTORS[i].name, MOTORS[i].in1, MOTORS[i].in2, MOTORS[i].encA, MOTORS[i].encB,
                  MOTORS[i].wheelDiameterMm, encOk[i] ? "" : "ENCODER SETUP FAILED");
  }
  Serial.println("All motors OFF. Turn a wheel by hand to see its encoder, or press t for the self-test.");
  help();
}

void loop() {
  while (Serial.available()) handleKey(Serial.read());
  driveUpdate();

  static uint32_t lastMs = 0;
  static int32_t lastCount = 0;
  uint32_t now = millis();
  if (now - lastMs < 200) return;
  float dt = (now - lastMs) * 1e-3f;
  lastMs = now;
  static int lastSel = -1;
  if (sel != lastSel) { lastSel = sel; lastCount = E().count(); }  // no fake jump when switching motors
  int32_t count = E().count();
  int32_t d = motor::countDelta(count, lastCount);
  lastCount = count;

  static bool wasMoving = false;
  bool moving = d != 0 || cmd != 0;
  if (!moving && !wasMoving) return;  // quiet while everything is still
  wasMoving = moving;

  float r = motor::rpm(d, dt, ENC_COUNTS_PER_MOTOR_REV);
  Serial.printf("M%d cmd:%+4.0f%% count:%7ld d:%+5ld rpm:%+6.0f", sel + 1, cmd * 100, (long)count, (long)d, r);
  if (MOTOR_GEAR_RATIO > 0) Serial.printf(" out:%+6.1f mm/s:%+5.0f", r / MOTOR_GEAR_RATIO, surfaceMmS(r));
  Serial.printf(" revs:%+.2f\n", (float)count / ENC_COUNTS_PER_MOTOR_REV);

  // Driving but no counts: the encoder isn't seen (or the motor is stalled). Warn once per run.
  static uint32_t stillMs = 0;
  static bool warned = false;
  if (fabsf(cmd) >= 0.2f && d == 0) {
    stillMs += 200;
    if (stillMs >= 1000 && !warned) {
      warned = true;
      Serial.println("WARNING: driving but no encoder counts - motor stalled/unpowered, or encoder not connected");
    }
  } else {
    stillMs = 0;
    if (cmd == 0) warned = false;
  }
}
