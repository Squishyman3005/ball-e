#include "QuadEncoder.h"
#include "driver/gpio.h"
#include "esp_attr.h"

static constexpr int LIMIT = 30000;  // hardware counter range; the driver adds overflows into a 32-bit total

// An event callback must be registered for the PCNT interrupt to run, and the interrupt is what folds each
// overflow at +-LIMIT into the accumulated count. Nothing else to do here.
static bool IRAM_ATTR onReach(pcnt_unit_handle_t, const pcnt_watch_event_data_t *, void *) { return false; }

bool QuadEncoder::begin(int pinA, int pinB, bool reverse, uint32_t glitchNs, bool pullups) {
  if (reverse) { int t = pinA; pinA = pinB; pinB = t; }
  pinA_ = pinA;
  pinB_ = pinB;

  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit = -LIMIT;
  ucfg.high_limit = LIMIT;
  ucfg.flags.accum_count = 1;
  pcnt_unit_handle_t unit = nullptr;
  if (pcnt_new_unit(&ucfg, &unit) != ESP_OK) return false;

  pcnt_glitch_filter_config_t fcfg = {};
  fcfg.max_glitch_ns = glitchNs;
  pcnt_unit_set_glitch_filter(unit, &fcfg);

  // Full x4 decoding: each channel counts the edges of one signal, with direction taken from the other's level.
  pcnt_chan_config_t acfg = {};
  acfg.edge_gpio_num = pinA;
  acfg.level_gpio_num = pinB;
  pcnt_channel_handle_t chA = nullptr, chB = nullptr;
  pcnt_chan_config_t bcfg = {};
  bcfg.edge_gpio_num = pinB;
  bcfg.level_gpio_num = pinA;
  if (pcnt_new_channel(unit, &acfg, &chA) != ESP_OK || pcnt_new_channel(unit, &bcfg, &chB) != ESP_OK) {
    pcnt_del_unit(unit);
    return false;
  }
  pcnt_channel_set_edge_action(chA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(chA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(chB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(chB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  pcnt_unit_add_watch_point(unit, LIMIT);
  pcnt_unit_add_watch_point(unit, -LIMIT);
  pcnt_event_callbacks_t cbs = {};
  cbs.on_reach = onReach;
  pcnt_unit_register_event_callbacks(unit, &cbs, nullptr);

  if (pullups) {  // after channel setup, which (re)configures the pins as inputs
    gpio_pullup_en((gpio_num_t)pinA);
    gpio_pullup_en((gpio_num_t)pinB);
  }

  if (pcnt_unit_enable(unit) != ESP_OK || pcnt_unit_clear_count(unit) != ESP_OK || pcnt_unit_start(unit) != ESP_OK) {
    pcnt_del_unit(unit);
    return false;
  }
  unit_ = unit;
  return true;
}

int32_t QuadEncoder::count() const {
  int c = 0;
  if (unit_) pcnt_unit_get_count(unit_, &c);
  return c;
}

void QuadEncoder::reset() {
  if (unit_) pcnt_unit_clear_count(unit_);
}

int QuadEncoder::levelA() const { return pinA_ >= 0 ? gpio_get_level((gpio_num_t)pinA_) : -1; }
int QuadEncoder::levelB() const { return pinB_ >= 0 ? gpio_get_level((gpio_num_t)pinB_) : -1; }
