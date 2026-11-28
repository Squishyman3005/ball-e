/*
  Interactive calibration for the 360 servo (ESP32-S3). Finds the pulse where it stops and its dead zone.
    pio run -e servo_cal -t upload && pio device monitor -e servo_cal
  Keys (no Enter needed):
    s  stop pulse 1500 us        o  outputs off (no pulses)
    z / x   -1 / +1 us           a / d   -10 / +10 us
    f  full one way (2000 us)    r  full the other way (1000 us)
    l  mark current pulse as LOW edge of the still zone
    h  mark current pulse as HIGH edge of the still zone   -> prints the values for include/servo_config.h
  Procedure: press s. If it creeps, nudge with z/x until it is completely still. Then press x repeatedly until
  it just starts turning, back off 1 us, press h. Go back down with z past the still zone until it just turns
  the other way, back off 1 us, press l.
*/
#include <Arduino.h>
#include "servo_config.h"

static int  pulseUs = 1500;
static bool output  = false;
static int  lowEdge = -1, highEdge = -1;

static void apply() {
  uint32_t period = 1000000 / SERVO_HZ;
  uint32_t duty = output ? (uint32_t)((uint64_t)pulseUs * (1u << SERVO_PWM_BITS) / period) : 0;
  ledcWrite(SERVO_PIN, duty);
  if (output) Serial.printf("pulse %d us\n", pulseUs);
  else        Serial.println("outputs off");
}

static void report() {
  if (lowEdge < 0 || highEdge < 0) {
    Serial.printf("edges so far: low=%d high=%d (mark both)\n", lowEdge, highEdge);
    return;
  }
  float stop = (lowEdge + highEdge) / 2.0f;
  float band = (highEdge - lowEdge) / 2.0f + 1;  // +1: first moving pulse is one step beyond each edge
  Serial.printf("\nstill zone %d..%d us  ->  in include/servo_config.h set:\n", lowEdge, highEdge);
  Serial.printf("  m.stopUs     = %.1f;\n  m.deadbandUs = %.1f;\n\n", stop, band);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  if (!ledcAttach(SERVO_PIN, SERVO_HZ, SERVO_PWM_BITS)) Serial.println("ledcAttach failed");
  ledcWrite(SERVO_PIN, 0);
  Serial.println("\nservo_cal: outputs OFF. Press s to start at 1500 us. Keys: s o z x a d f r l h");
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 's': pulseUs = 1500; output = true; break;
    case 'o': output = false; break;
    case 'z': pulseUs -= 1;  output = true; break;
    case 'x': pulseUs += 1;  output = true; break;
    case 'a': pulseUs -= 10; output = true; break;
    case 'd': pulseUs += 10; output = true; break;
    case 'f': pulseUs = 2000; output = true; break;
    case 'r': pulseUs = 1000; output = true; break;
    case 'l': lowEdge = pulseUs;  report(); return;
    case 'h': highEdge = pulseUs; report(); return;
    default: return;
  }
  pulseUs = constrain(pulseUs, 900, 2100);
  apply();
}
