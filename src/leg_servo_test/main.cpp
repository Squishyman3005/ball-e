/*
  Leg servo calibration (robot_clasp), include/robot_config.h:
    - the two-point servo calibration LEG_CAL_US_A/B at known leg angles LEG_CAL_DEG_A/B (put the leg at a known
      angle with a square or a phone level, read the pulse here), which the ball geometry needs, or
    - hand-measured LEG_UP_US / LEG_DOWN_US, if not using the geometry.
    pio run -e leg_servo_test -t upload && pio device monitor -e leg_servo_test
  Servos on the 5 V buck (ground shared with the S3), signals on LEG_SERVO_PINS. The motors are held coasting.
  Only ONE servo ever gets pulses: selecting another leg releases the previous one (signal held low). These
  1501MGs keep holding their last position without a signal, so a released leg stays put rather than going limp;
  only one servo is ever MOVING, which is what keeps the buck's peak current down.
  Keys:
    1 2 3   select leg (starts released: no pulses until you move it)
    + -     +-10 us       ] [   +-50 us       c   1500 us (center)
    u d     jump to this leg's up / down target (from the geometry if it solves, else LEG_UP_US / LEG_DOWN_US)
    x       release (no pulses)      p   print the current values
    s       signal check: share of time each servo pin is high over 40 ms (holding ~5-11%, released exactly 0%)
  Every pulse is clamped to LEG_SERVO_MIN_US..LEG_SERVO_MAX_US (1501MG travel). Go slowly near the ball: the
  "down" value is where the wheel just presses onto the ball, not where the servo stalls.
*/
#include <Arduino.h>
#include "driver/gpio.h"
#include "LegServos.h"
#include "MotorDriver.h"
#include "motor_config.h"
#include "leg_report.h"
#include "robot_config.h"

static LegServos   legs;
static MotorDriver drv[MOTOR_COUNT];
static int   sel = 0;
static float us[MOTOR_COUNT] = {1500, 1500, 1500};
static bool  live = false;  // is the selected leg getting pulses
static LegTargets legT;

static void show() {
  Serial.printf("leg %d (GPIO%d): %s %4.0f us", sel + 1, LEG_SERVO_PINS[sel], live ? "holding" : "released",
                us[sel]);
  balance::ServoCal cal = legServoCal(sel);
  if (cal.valid()) Serial.printf(" = %5.1f deg", balance::servoDegForUs(cal, us[sel]));
  Serial.printf("   targets up=%.0f down=%.0f us\n", legT.upUs[sel], legT.downUs[sel]);
}

// Samples each servo signal pin over two 20 ms frames. Reads the pad itself (input buffer enabled alongside the
// MCPWM output), so it shows what the servo actually receives.
static void signalCheck() {
  for (int i = 0; i < MOTOR_COUNT; i++) gpio_input_enable((gpio_num_t)LEG_SERVO_PINS[i]);
  for (int i = 0; i < MOTOR_COUNT; i++) {
    int high = 0, n = 0;
    for (uint32_t t0 = micros(); micros() - t0 < 40000; n++) high += gpio_get_level((gpio_num_t)LEG_SERVO_PINS[i]);
    Serial.printf("  leg %d (GPIO%d): high %5.2f%% of %d samples -> %s\n", i + 1, LEG_SERVO_PINS[i], 100.0f * high / n,
                  n, high ? "PULSES" : "no pulses");
  }
}

static void move(float to) {
  us[sel] = constrain(to, (float)LEG_SERVO_MIN_US, (float)LEG_SERVO_MAX_US);
  legs.writeUs(sel, us[sel]);
  live = true;
  show();
}

void setup() {
  holdLegServoSignalsLow();  // first: powered servos must never see a floating signal pin
  for (int i = 0; i < MOTOR_COUNT; i++)  // motors coasting first
    drv[i].begin(MOTORS[i].in1, MOTORS[i].in2, MOTORS[i].motorReverse, MOTOR_PWM_HZ, MOTOR_PWM_BITS);
  Serial.begin(115200);
  delay(300);
  Serial.println("\nleg_servo_test: one leg at a time. 1/2/3 select, +/- ]/[ move, c center, u/d config, x release");
  if (!legs.begin(LEG_SERVO_PINS, LEG_SERVO_MIN_US, LEG_SERVO_MAX_US)) {
    Serial.println("ERROR: MCPWM setup failed");
    while (true) delay(1000);
  }
  legT = legTargets();
  printLegTargets(legT);
  for (int i = 0; i < MOTOR_COUNT; i++) us[i] = legT.upUs[i];
  show();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case '1': case '2': case '3':
        legs.release(sel);
        live = false;
        sel = c - '1';
        show();
        break;
      case '+': case '=': move(us[sel] + 10); break;
      case '-': case '_': move(us[sel] - 10); break;
      case ']': move(us[sel] + 50); break;
      case '[': move(us[sel] - 50); break;
      case 'c': move(1500); break;
      case 'u': move(legT.upUs[sel]); break;
      case 'd': move(legT.downUs[sel]); break;
      case 'x': legs.release(sel); live = false; show(); break;
      case 's': signalCheck(); break;
      case 'p':
        for (int i = 0; i < MOTOR_COUNT; i++) Serial.printf("  leg %d: %4.0f us\n", i + 1, us[i]);
        break;
    }
  }
}
