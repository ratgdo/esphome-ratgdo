#pragma once
// Included by each test's source ahead of its own functions: the main.cpp ESPHome generated for the
// test's config, whose entities are then in reach by their ids, and what drives it.
#include "main.cpp"

#include "esphome/components/host/preferences.h"
#include "esphome/components/ratgdo/ratgdo_uart.h"

#include <algorithm>
#include <cmath>

extern "C" {

void fw_setup() {
  esphome::host::setup_preferences();
  setup();
}

// Runs the main loop for ms of simulated time, and returns how long it was: the last pass can end later
uint32_t fw_run(uint32_t ms) {
  const uint32_t start = esphome::millis();
  while (esphome::millis() - start < ms) {
    loop();
  }
  return esphome::millis() - start;
}

// Finds an entity by its name; the value is NAN while the entity has no state yet
bool fw_state(const char *name, float *value) {
  const auto find = [&](const auto &entities) {
    for (auto *entity : entities) {
      if (entity->get_name() == name) {
        *value = entity->has_state() ? static_cast<float>(entity->state) : NAN;
        return true;
      }
    }
    return false;
  };
  bool found = false;
#ifdef USE_BINARY_SENSOR
  found = found || find(esphome::App.get_binary_sensors());
#endif
#ifdef USE_SENSOR
  found = found || find(esphome::App.get_sensors());
#endif
#ifdef USE_NUMBER
  found = found || find(esphome::App.get_numbers());
#endif
  return found;
}

// Bytes from the opener
void fw_receive(const uint8_t *data, size_t len) {
  auto &received = esphome::ratgdo::RatgdoUART::received;
  received.insert(received.end(), data, data + len);
}

// Takes up to max of the bytes ratgdo sent
size_t fw_sent(uint8_t *data, size_t max) {
  auto &sent = esphome::ratgdo::RatgdoUART::sent;
  const size_t len = std::min(max, sent.size());
  std::copy_n(sent.begin(), len, data);
  sent.erase(sent.begin(), sent.begin() + len);
  return len;
}
}
