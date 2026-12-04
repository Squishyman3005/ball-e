// Leg servo signal pins (robot_clasp build: three Power HD 1501MG servos, leg i carries motor i). Their power comes
// from the 5 V buck, so they stay powered whatever firmware is running.
#pragma once
#include <Arduino.h>

constexpr int LEG_SERVO_PIN_COUNT = 3;
constexpr int LEG_SERVO_PINS[LEG_SERVO_PIN_COUNT] = {4, 11, 12};

// A powered servo on a floating signal pin reads noise (e.g. the motors' 20 kHz PWM) as pulses and drives its leg
// to random positions. Every robot firmware calls this first thing in setup(): no pulses, so each servo just holds
// where it is. The clasp builds then hand the pins to LegServos, which also holds them low until a leg moves.
// Pins still float from reset until this runs; a 10k pull-down on each signal line covers that window too.
inline void holdLegServoSignalsLow() {
  for (int pin : LEG_SERVO_PINS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
}
