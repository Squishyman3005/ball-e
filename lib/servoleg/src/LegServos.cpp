#include "LegServos.h"

static constexpr uint32_t TICK_HZ = 1000000;  // 1 tick = 1 us, so compare values are pulse widths in us
static constexpr uint32_t PERIOD_TICKS = 20000;  // 20 ms = 50 Hz servo frame

bool LegServos::begin(const int pins[COUNT], int minUs, int maxUs) {
  minUs_ = minUs;
  maxUs_ = maxUs;

  mcpwm_timer_config_t tc = {};
  tc.group_id = 0;
  tc.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  tc.resolution_hz = TICK_HZ;
  tc.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  tc.period_ticks = PERIOD_TICKS;
  if (mcpwm_new_timer(&tc, &timer_) != ESP_OK) return false;

  for (int i = 0; i < COUNT; i++) {
    mcpwm_oper_handle_t oper = nullptr;
    mcpwm_operator_config_t oc = {};
    oc.group_id = 0;
    if (mcpwm_new_operator(&oc, &oper) != ESP_OK || mcpwm_operator_connect_timer(oper, timer_) != ESP_OK) return false;

    mcpwm_comparator_config_t cc = {};
    cc.flags.update_cmp_on_tez = true;  // new pulse widths take effect at the start of a frame: no runt pulses
    if (mcpwm_new_comparator(oper, &cc, &cmp_[i]) != ESP_OK) return false;

    mcpwm_generator_config_t gc = {};
    gc.gen_gpio_num = pins[i];
    if (mcpwm_new_generator(oper, &gc, &gen_[i]) != ESP_OK) return false;
    // Hold low before anything else can happen on the pin.
    mcpwm_generator_set_force_level(gen_[i], 0, true);

    mcpwm_comparator_set_compare_value(cmp_[i], (uint32_t)minUs_);
    // High at the start of each 20 ms frame, low when the counter reaches the pulse width.
    mcpwm_generator_set_action_on_timer_event(
        gen_[i], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(
        gen_[i], MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmp_[i], MCPWM_GEN_ACTION_LOW));
  }

  if (mcpwm_timer_enable(timer_) != ESP_OK || mcpwm_timer_start_stop(timer_, MCPWM_TIMER_START_NO_STOP) != ESP_OK)
    return false;
  ok_ = true;
  return true;
}

void LegServos::writeUs(int i, float us) {
  if (!ok_ || i < 0 || i >= COUNT) return;
  if (!(us == us)) return;  // NaN: keep the last pulse
  if (us < minUs_) us = minUs_;
  if (us > maxUs_) us = maxUs_;
  mcpwm_comparator_set_compare_value(cmp_[i], (uint32_t)(us + 0.5f));
  if (released_[i]) {
    mcpwm_generator_set_force_level(gen_[i], -1, true);  // -1 = stop forcing: the PWM actions drive the pin
    released_[i] = false;
  }
}

void LegServos::release(int i) {
  if (!ok_ || i < 0 || i >= COUNT) return;
  mcpwm_generator_set_force_level(gen_[i], 0, true);
  released_[i] = true;
}

void LegServos::releaseAll() {
  for (int i = 0; i < COUNT; i++) release(i);
}
