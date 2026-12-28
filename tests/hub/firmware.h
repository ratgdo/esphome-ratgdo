#pragma once
// Included by each test's source ahead of its own functions: the main.cpp ESPHome generated for the
// test's config, whose entities are then in reach by their ids, and what drives it. The hub's
// id has to be hub.
#include "main.cpp"

#include "esphome/components/host/preferences.h"
#include "esphome/components/ratgdo/ratgdo_uart.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace {

using esphome::EntityBase;

// What an entity shows, as a number: NAN while it has no state yet, nothing for one that shows none
std::optional<float> shown(EntityBase *entity) { return std::nullopt; }
template<typename T>
  requires requires(T *entity) { static_cast<float>(entity->state); }
std::optional<float> shown(T *entity) {
  return entity->has_state() ? static_cast<float>(entity->state) : NAN;
}
const char *text(EntityBase *entity) { return nullptr; }
// What a user does to it. The sensors take no command
bool command(EntityBase *entity, float value) { return false; }

#ifdef USE_TEXT_SENSOR
const char *text(esphome::text_sensor::TextSensor *entity) { return entity->state.c_str(); }
#endif
#ifdef USE_BUTTON
bool command(esphome::button::Button *entity, float value) {
  entity->press();
  return true;
}
#endif
#ifdef USE_NUMBER
bool command(esphome::number::Number *entity, float value) {
  entity->make_call().set_value(value).perform();
  return true;
}
#endif
#ifdef USE_SWITCH
bool command(esphome::switch_::Switch *entity, float value) {
  entity->control(value != 0);
  return true;
}
#endif
#ifdef USE_LIGHT
std::optional<float> shown(esphome::light::LightState *entity) { return entity->remote_values.is_on(); }
bool command(esphome::light::LightState *entity, float value) {
  entity->make_call().set_state(value != 0).perform();
  return true;
}
#endif
#ifdef USE_LOCK
std::optional<float> shown(esphome::lock::Lock *entity) {
  return entity->state == esphome::lock::LOCK_STATE_NONE ? NAN : entity->state == esphome::lock::LOCK_STATE_LOCKED;
}
bool command(esphome::lock::Lock *entity, float value) {
  value != 0 ? entity->lock() : entity->unlock();
  return true;
}
#endif
#ifdef USE_COVER
std::optional<float> shown(esphome::cover::Cover *entity) { return entity->position; }
bool command(esphome::cover::Cover *entity, float value) {
  entity->make_call().set_position(value).perform();
  return true;
}
#endif
#ifdef USE_SELECT
std::optional<float> shown(esphome::select::Select *entity) {
  return entity->active_index().has_value() ? *entity->active_index() : NAN;
}
bool command(esphome::select::Select *entity, float value) {
  entity->make_call().set_index(value).perform();
  return true;
}
#endif

// Calls action with the entity called name, of any type; false without one
template<typename F> bool with_entity(const char *name, F action) {
#define ENTITY_TYPE_(type, singular, plural, count, upper) \
  for (auto *entity : esphome::App.get_##plural()) { \
    if (entity->get_name() == name) { \
      return action(entity); \
    } \
  }
#define ENTITY_CONTROLLER_TYPE_(type, singular, plural, count, upper, callback) \
  ENTITY_TYPE_(type, singular, plural, count, upper)
#include "esphome/core/entity_types.h"
#undef ENTITY_TYPE_
#undef ENTITY_CONTROLLER_TYPE_
  return false;
}

}  // namespace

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

// What the entity called name shows; false without one that shows a number
bool fw_state(const char *name, float *value) {
  return with_entity(name, [value](auto *entity) {
    const std::optional<float> state = shown(entity);
    *value = state.value_or(NAN);
    return state.has_value();
  });
}

// What a user does to the entity called name; false without one that takes commands
bool fw_command(const char *name, float value) {
  return with_entity(name, [value](auto *entity) { return command(entity, value); });
}

// The text the text sensor called name shows, nullptr without one
const char *fw_text(const char *name) {
  const char *shown = nullptr;
  with_entity(name, [&shown](auto *entity) {
    shown = text(entity);
    return true;
  });
  return shown;
}

// What ESPHome does ahead of a restart, for an update for example
void fw_shut_down() { esphome::App.run_safe_shutdown_hooks(); }
bool fw_line_released() { return esphome::ratgdo::RatgdoUART::released; }

int door_state() { return static_cast<int>(*hub->door_state); }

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
