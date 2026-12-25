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
static gpio_num_t in_pin;
static uint32_t ring[SIZE];  // us since the start, shifted up by one, and the level
static volatile uint32_t count = 0;
static volatile uint32_t lost = 0;
static volatile bool on = false;
static uint32_t started_at = 0;
static uint32_t printed = 0;
static bool first = false;
static bool printing = false;
static pcnt_unit_handle_t counter = nullptr;

static void IRAM_ATTR on_edge(void *) {
  if (!on)
    return;
  const uint32_t i = count;
  if (i >= SIZE) {
    lost = lost + 1;
    return;
  }
  ring[i] = ((static_cast<uint32_t>(esp_timer_get_time()) - started_at) << 1) | gpio_ll_get_level(&GPIO, in_pin);
  count = i + 1;
}

// Counts rising edges in hardware, also those too short for the interrupt
inline void counter_init() {
  pcnt_unit_config_t unit = {};
  unit.low_limit = -32768;
  unit.high_limit = 32767;
  ESP_ERROR_CHECK(pcnt_new_unit(&unit, &counter));
  pcnt_chan_config_t chan = {};
  chan.edge_gpio_num = in_pin;
  chan.level_gpio_num = -1;
  pcnt_channel_handle_t channel = nullptr;
  ESP_ERROR_CHECK(pcnt_new_channel(counter, &chan, &channel));
  ESP_ERROR_CHECK(
      pcnt_channel_set_edge_action(channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));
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

inline void start(bool pull_up) {
  on = false;
  printing = false;
  gpio_set_pull_mode(in_pin, pull_up ? GPIO_PULLUP_ONLY : GPIO_PULLDOWN_ONLY);
  esp_rom_delay_us(100);  // a floating line follows the new pull
  count = 0;
  lost = 0;
  pcnt_unit_clear_count(counter);
  first = gpio_get_level(in_pin);
  started_at = static_cast<uint32_t>(esp_timer_get_time());
  on = true;
  ESP_LOGI(TAG, "START pull=%s level=%d", pull_up ? "up" : "down", first);
}

inline void stop() {
  on = false;
  int rises = 0;
  pcnt_unit_get_count(counter, &rises);
  uint32_t seen = 0;
  for (uint32_t i = 0; i < count; i++)
    seen += ring[i] & 1;
  const auto us = static_cast<uint32_t>(esp_timer_get_time()) - started_at;
  ESP_LOGI(TAG, "END edges=%u first=%d us=%u rises=%u counted=%d lost=%u %s", (unsigned) count, first, (unsigned) us,
           (unsigned) seen, rises, (unsigned) lost, lost == 0 && (int) seen == rises ? "OK" : "INCOMPLETE");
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
    used += snprintf(line + used, sizeof(line) - used, " %u%c", (unsigned) (ring[printed] >> 1),
                     (ring[printed] & 1) ? 'H' : 'L');
  if (used != 0)
    ESP_LOGI(TAG, "D %u:%s", (unsigned) from, line);
  if (printed >= count) {
    printing = false;
    ESP_LOGI(TAG, "DONE %u", (unsigned) count);
  }
}
}  // namespace line_rec
