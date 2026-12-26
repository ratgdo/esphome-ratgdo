#pragma once
#include <cstdio>
#include <driver/gpio.h>
#include <driver/pulse_cnt.h>
#include <esp_attr.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <hal/gpio_ll.h>
#include "esphome/core/log.h"

// Test-only edge recorder for line_recorder.yaml
namespace line_rec {
static constexpr const char *TAG = "line_rec";
static constexpr uint32_t SIZE = 12000;
static constexpr int COUNT_LIMIT = 30000;  // more than the ring holds
static gpio_num_t in_pin;
static uint32_t ring[SIZE];  // us since the start; the levels take turns, starting from first
static volatile uint32_t count = 0;
static volatile uint32_t lost = 0;
static volatile uint32_t spikes = 0;
static volatile bool level = false;
static volatile bool overflowed = false;  // the counter passed its limit and started again from 0
static volatile bool on = false;
static uint32_t started_at = 0;
static uint32_t printed = 0;
static bool first = false;
static bool printing = false;
static pcnt_unit_handle_t counter = nullptr;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static void IRAM_ATTR on_edge(void *) {
  if (!on)
    return;
  const auto us = static_cast<uint32_t>(esp_timer_get_time()) - started_at;
  // A spike is over by now, and the counter's filter leaves it out as well. Read twice: a second spike can hit one
  // read, and its two extra edges could make up for two lost ones.
  for (int reads = 0; reads < 2; reads++) {
    if ((gpio_ll_get_level(&GPIO, in_pin) != 0) == level) {
      spikes = spikes + 1;
      return;
    }
    esp_rom_delay_us(1);
  }
  level = !level;
  const uint32_t i = count;
  if (i >= SIZE) {
    lost = lost + 1;
    return;
  }
  ring[i] = us;
  count = i + 1;
}

static bool IRAM_ATTR on_limit(pcnt_unit_handle_t, const pcnt_watch_event_data_t *, void *) {
  overflowed = true;
  return false;
}

// Counts every edge in hardware, also those too close together for the interrupt
inline void counter_init() {
  pcnt_unit_config_t unit = {};
  unit.low_limit = -32768;
  unit.high_limit = COUNT_LIMIT;
  ESP_ERROR_CHECK(pcnt_new_unit(&unit, &counter));
  const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};  // less than the interrupt takes to start
  ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(counter, &filter));
  pcnt_chan_config_t chan = {};
  chan.edge_gpio_num = in_pin;
  chan.level_gpio_num = -1;
  pcnt_channel_handle_t channel = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(counter, &chan, &channel));
  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
  const pcnt_event_callbacks_t callbacks = {.on_reach = on_limit};
  ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(counter, &callbacks, nullptr));
  ESP_ERROR_CHECK(pcnt_unit_add_watch_point(counter, COUNT_LIMIT));  // in force after the clear in start()
  ESP_ERROR_CHECK(pcnt_unit_enable(counter));
  ESP_ERROR_CHECK(pcnt_unit_start(counter));
}

inline void init(int in, int ratgdo_rx) {
  // LOW is the idle line: a floating RX reads as a busy one, and ratgdo then holds its packets back
  const auto idle_pin = static_cast<gpio_num_t>(ratgdo_rx);
  gpio_reset_pin(idle_pin);
  gpio_set_level(idle_pin, 0);
  gpio_set_direction(idle_pin, GPIO_MODE_OUTPUT);
  in_pin = static_cast<gpio_num_t>(in);
  gpio_reset_pin(in_pin);
  gpio_set_direction(in_pin, GPIO_MODE_INPUT);
  counter_init();
  gpio_set_intr_type(in_pin, GPIO_INTR_ANYEDGE);
  gpio_install_isr_service(ESP_INTR_FLAG_IRAM);  // refused when it is there already, which is fine
  ESP_ERROR_CHECK(gpio_isr_handler_add(in_pin, on_edge, nullptr));
}

// An edge whose interrupt has not run yet
inline bool edge_waits() {
  const uint32_t pin = in_pin;
  return ((pin < 32 ? GPIO.status >> pin : GPIO.status1.intr_st >> (pin - 32)) & 1) != 0;
}

// Runs step and sets on with the interrupt masked, again until no edge came in between: the ring and the counter
// then start or end at the same edge. A line that never pauses for it counts as a lost edge.
template<typename F> void switch_recording(bool to, F step) {
  for (int tries = 0; tries < 1000; tries++) {
    portENTER_CRITICAL(&mux);
    step();
    const bool same = !edge_waits();
    if (same)
      on = to;
    portEXIT_CRITICAL(&mux);
    if (same)
      return;
  }
  on = false;
  lost = lost + 1;
}

inline void start(bool pull_up) {
  on = false;
  printing = false;
  if (!GPIO_IS_VALID_OUTPUT_GPIO(in_pin)) {
    ESP_LOGW(TAG, "Not started: GPIO%d has no pull-up or pull-down", (int) in_pin);
    return;
  }
  gpio_set_pull_mode(in_pin, pull_up ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
  esp_rom_delay_us(100);  // a floating line follows the new pull
  count = 0;
  lost = 0;
  spikes = 0;
  switch_recording(true, [] {
    pcnt_unit_clear_count(counter);
    overflowed = false;
    first = gpio_ll_get_level(&GPIO, in_pin) != 0;
    level = first;
    started_at = static_cast<uint32_t>(esp_timer_get_time());
  });
  if (!on) {
    ESP_LOGW(TAG, "Not started: the line is too busy");
    return;
  }
  ESP_LOGI(TAG, "START pull=%s level=%d", pull_up ? "up" : "down", first);
}

inline void stop() {
  if (!on) {
    ESP_LOGW(TAG, "Nothing to stop: no recording is running");
    return;
  }
  int counted = 0;
  switch_recording(false, [&counted] { pcnt_unit_get_count(counter, &counted); });
  esp_rom_delay_us(20);  // an overflow that waited behind the mask is marked now
  const auto us = static_cast<uint32_t>(esp_timer_get_time()) - started_at;
  ESP_LOGI(TAG, "END edges=%u first=%d us=%u counted=%d lost=%u spikes=%u %s", (unsigned) count, first, (unsigned) us,
           counted, (unsigned) lost, (unsigned) spikes,
           lost == 0 && !overflowed && (int) count == counted ? "OK" : "INCOMPLETE");
  printed = 0;
  printing = true;
}

// A few lines a pass, each with the number of its first edge, so a lost line shows
inline void loop() {
  if (!printing)
    return;
  char line[208];
  int used = 0;
  const uint32_t from = printed;
  for (int n = 0; n < 16 && printed < count; n++, printed++)
    used += snprintf(line + used, sizeof(line) - used, " %u%c", (unsigned) ring[printed],
                     (printed % 2 == 0) != first ? 'H' : 'L');
  if (used != 0)
    ESP_LOGI(TAG, "D %u:%s", (unsigned) from, line);
  if (printed >= count) {
    printing = false;
    ESP_LOGI(TAG, "DONE %u", (unsigned) count);
  }
}
}  // namespace line_rec
