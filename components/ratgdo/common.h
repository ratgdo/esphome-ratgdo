#pragma once

#include <cstdint>

#include "esphome/core/log.h"

namespace esphome::ratgdo {

enum LogLevel : uint8_t {
    LOG_LEVEL_NORMAL = 0,
    LOG_LEVEL_VERBOSE = 1,
    LOG_LEVEL_VERBOSE_DISTANCE = 2,
};

extern uint8_t log_level;

} // namespace esphome::ratgdo

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
#define ESP_LOG1(tag, ...)                                                          \
    do {                                                                            \
        if (::esphome::ratgdo::log_level >= ::esphome::ratgdo::LOG_LEVEL_VERBOSE) { \
            ESP_LOGD(tag, __VA_ARGS__);                                             \
        } else {                                                                    \
            ESP_LOGV(tag, __VA_ARGS__);                                             \
        }                                                                           \
    } while (0)
#define ESP_LOG2 ESP_LOG1
#define ESP_LOG_DISTANCE(tag, ...)                                                           \
    do {                                                                                     \
        if (::esphome::ratgdo::log_level >= ::esphome::ratgdo::LOG_LEVEL_VERBOSE_DISTANCE) { \
            ESP_LOGD(tag, __VA_ARGS__);                                                      \
        } else {                                                                             \
            ESP_LOGV(tag, __VA_ARGS__);                                                      \
        }                                                                                    \
    } while (0)
#else
#define ESP_LOG1(tag, ...)                                                          \
    do {                                                                            \
        if (::esphome::ratgdo::log_level >= ::esphome::ratgdo::LOG_LEVEL_VERBOSE) { \
            ESP_LOGD(tag, __VA_ARGS__);                                             \
        }                                                                           \
    } while (0)
#define ESP_LOG2 ESP_LOG1
#define ESP_LOG_DISTANCE(tag, ...)                                                           \
    do {                                                                                     \
        if (::esphome::ratgdo::log_level >= ::esphome::ratgdo::LOG_LEVEL_VERBOSE_DISTANCE) { \
            ESP_LOGD(tag, __VA_ARGS__);                                                      \
        }                                                                                    \
    } while (0)
#endif

// ESPHome 2026.10 and later keep log tags in flash on ESP8266; older releases lack the macro
#ifndef ESPHOME_LOG_TAG
#define ESPHOME_LOG_TAG(name, tag) static const char* const name = tag
#endif
