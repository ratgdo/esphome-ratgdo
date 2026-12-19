#pragma once
// Stand-in for esphome/core/log.h: log lines go to the test's event list.
#include <cstdarg>

namespace esphome {
struct LogString; // a string that may be in flash, as in ESPHome
void test_log(char level, const char* tag, const char* format, ...) __attribute__((format(printf, 3, 4)));
// As ESPHome's: a log call whose level is chosen at run time
void esp_log_printf_(int level, const char* tag, int line, const char* format, ...) __attribute__((format(printf, 4, 5)));
} // namespace esphome

#define ESPHOME_LOG_LEVEL_WARN 2
#define ESPHOME_LOG_LEVEL_DEBUG 5
#define ESPHOME_LOG_FORMAT(format) format
#define ESPHOME_LOG_TAG(name, tag) static constexpr const char* const name = tag
#define LOG_STR(s) (reinterpret_cast<const ::esphome::LogString*>(s))
#define LOG_STR_ARG(s) (reinterpret_cast<const char*>(s))
#define ESP_LOGE(tag, ...) ::esphome::test_log('E', tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) ::esphome::test_log('W', tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...) ::esphome::test_log('I', tag, __VA_ARGS__)
#define ESP_LOGD(tag, ...) ::esphome::test_log('D', tag, __VA_ARGS__)
#define ESP_LOGV(tag, ...) ::esphome::test_log('V', tag, __VA_ARGS__)
#define ESP_LOG1(tag, ...) ::esphome::test_log('1', tag, __VA_ARGS__)
