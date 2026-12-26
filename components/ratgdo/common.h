#pragma once

#include <cstdint>

#include "esphome/core/log.h"

namespace esphome::ratgdo {

enum LogLevel : uint8_t {
  LOG_LEVEL_NORMAL = 0,
  LOG_LEVEL_VERBOSE = 1,
  LOG_LEVEL_VERBOSE_DISTANCE = 2,
};

// LOG_STATE()'s log line
void log_state(const LogString *what, const LogString *state);

// Runtime diagnostic log level; intentionally not persisted so devices reset to Normal on reboot.
extern LogLevel log_level;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

}  // namespace esphome::ratgdo

// One call per line: a build with the logger at VERBOSE or above always logs these, and other builds log them when the
// runtime level reaches min_level; the ESPHOME_LOG_LEVEL check folds away at compile time.
#define RATGDO_LOG_AT(min_level, tag, ...) \
  do { \
    if (ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE || ::esphome::ratgdo::log_level >= (min_level)) { \
      ESP_LOGD(tag, __VA_ARGS__); \
    } \
  } while (0)

#define ESP_LOG1(tag, ...) RATGDO_LOG_AT(::esphome::ratgdo::LOG_LEVEL_VERBOSE, tag, __VA_ARGS__)
#define ESP_LOG_DISTANCE(tag, ...) RATGDO_LOG_AT(::esphome::ratgdo::LOG_LEVEL_VERBOSE_DISTANCE, tag, __VA_ARGS__)

// Logs "<what> state=<state>". The level is checked here, not in log_state(): with a logger below DEBUG the names of
// the states are not built in either
#define LOG_STATE(what, state) \
  do { \
    if (ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_DEBUG) { \
      ::esphome::ratgdo::log_state(LOG_STR(what), state); \
    } \
  } while (0)
