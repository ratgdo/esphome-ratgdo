#pragma once
// Included by each test's source ahead of its own functions: the main.cpp ESPHome generated for the
// test's config, whose entities are then in reach by their ids, and what drives it. The hub's
// id has to be hub.
#include "main.cpp"

#include "esphome/components/host/preferences.h"
#include "esphome/components/ratgdo/ratgdo_uart.h"

#include <algorithm>
#include <cmath>

extern "C" {

// False when the library was set up before: its globals are then not those of a power-up
bool fw_setup() {
  static bool done = false;
  if (done) {
    return false;
  }
  done = true;
  esphome::host::setup_preferences();
  setup();
  return true;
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
#ifdef USE_BINARY_SENSOR
  if (find(esphome::App.get_binary_sensors())) {
    return true;
  }
#endif
#ifdef USE_SENSOR
  if (find(esphome::App.get_sensors())) {
    return true;
  }
#endif
#ifdef USE_NUMBER
  if (find(esphome::App.get_numbers())) {
    return true;
  }
#endif
  return false;
}

int door_state() { return static_cast<int>(*hub->door_state); }
int light_state() { return static_cast<int>(*hub->light_state); }
int lock_state() { return static_cast<int>(*hub->lock_state); }

// Bytes from the opener
void fw_receive(const uint8_t *data, size_t len) {
  std::for_each(data, data + len, esphome::ratgdo::RatgdoUART::receive);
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
