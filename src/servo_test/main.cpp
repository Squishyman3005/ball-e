/*
  Interactive test for the Power HD 1501MG position servo (ESP32-S3, signal on SERVO_PIN, include/servo_config.h).
    pio run -e servo_test -t upload && pio device monitor -e servo_test
  Starts with NO pulses (servo limp). Keys, no Enter needed:
    c  center (1500 us)          o  pulses off (limp)
    a / d   -10 / +10 us         q / e   -100 / +100 us
    [ / ]   go to 1000 / 2000 us (about -60 / +60 deg)
    w  sweep 1000 <-> 2000 us slowly, any key stops
    or type a pulse width and press Enter, e.g.  1650<Enter>
  Every command is clamped to SERVO_MIN_US..SERVO_MAX_US (800..2200 us) so it can't drive into its end stops.
  Printed angle is approximate: ~165 deg over 800..2200 us, 0 = center.
*/
#include <Arduino.h>
#include "servo_config.h"

static int  pulseUs = 1500;
static bool output = false;
static bool sweeping = false;
static int  sweepDir = 1;
static char numBuf[6];
static int  numLen = 0;

static void apply(bool quiet = false) {
  pulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t period = 1000000 / SERVO_HZ;
  ledcWrite(SERVO_PIN, output ? (uint32_t)((uint64_t)pulseUs * (1u << SERVO_PWM_BITS) / period) : 0);
  if (quiet) return;
  if (output) Serial.printf("pulse %4d us  (~%+.0f deg)\n", pulseUs, (pulseUs - 1500) * 165.0f / 1400.0f);
  else        Serial.println("pulses off (servo limp)");
}

static void help() {
  Serial.println("keys: c center | a/d -+10us | q/e -+100us | [ ] 1000/2000us | w sweep | o off | 1650<Enter>");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\nservo_test: 1501MG on GPIO%d, limits %d..%d us. Pulses OFF until a key is pressed.\n",
                SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  if (!ledcAttach(SERVO_PIN, SERVO_HZ, SERVO_PWM_BITS)) {
    Serial.println("ERROR: ledcAttach failed - no PWM output");
    while (true) delay(1000);
  }
  ledcWrite(SERVO_PIN, 0);
  help();
}

static void handleKey(char c) {
  if (sweeping) { sweeping = false; Serial.println("sweep stopped"); }
  if (c >= '0' && c <= '9') {
    if (numLen < 5) numBuf[numLen++] = c;
    return;
  }
  if ((c == '\r' || c == '\n')) {
    if (numLen == 0) return;
    numBuf[numLen] = 0;
    numLen = 0;
    int v = atoi(numBuf);
    if (v < SERVO_MIN_US || v > SERVO_MAX_US) {
      Serial.printf("%d us is outside %d..%d - ignored\n", v, SERVO_MIN_US, SERVO_MAX_US);
      return;
    }
    pulseUs = v; output = true; apply();
    return;
  }
  numLen = 0;
  switch (c) {
    case 'c': pulseUs = 1500; output = true; break;
    case 'o': output = false; break;
    case 'a': pulseUs -= 10;  output = true; break;
    case 'd': pulseUs += 10;  output = true; break;
    case 'q': pulseUs -= 100; output = true; break;
    case 'e': pulseUs += 100; output = true; break;
    case '[': pulseUs = 1000; output = true; break;
    case ']': pulseUs = 2000; output = true; break;
    case 'w': sweeping = true; output = true; Serial.println("sweeping 1000..2000 us (any key stops)"); return;
    case 'h': case '?': help(); return;
    default: return;
  }
  apply();
}

void loop() {
  while (Serial.available()) handleKey(Serial.read());

  if (sweeping) {  // ~500 us/s: a full 1000..2000 pass takes 2 s (~120 deg), gentle on the supply
    static uint32_t last = 0;
    if (millis() - last >= 20) {
      last = millis();
      pulseUs += 10 * sweepDir;
      if (pulseUs >= 2000) { pulseUs = 2000; sweepDir = -1; }
      if (pulseUs <= 1000) { pulseUs = 1000; sweepDir = 1; }
      apply(true);
      static uint32_t lastPrint = 0;
      if (millis() - lastPrint >= 250) { lastPrint = millis(); apply(); }
    }
  }
}
