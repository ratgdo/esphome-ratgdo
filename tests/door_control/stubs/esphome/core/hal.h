#pragma once
// Stand-in for esphome/core/hal.h: the clock is the test's simulated time.
#include <cstdint>

#define PROGMEM
#define IRAM_ATTR
#define HOT

namespace esphome {
uint32_t millis();
inline uint8_t progmem_read_byte(const uint8_t* addr) { return *addr; }
} // namespace esphome
