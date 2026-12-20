#pragma once
// Stand-in for esphome/core/hal.h: the clock is the test's simulated time.
#include <cstdint>
#include <cstring> // the real progmem.h uses strlen and strncmp, which hal.h brings in on the device

#define PROGMEM

namespace esphome {
uint32_t millis();
inline uint8_t progmem_read_byte(const uint8_t* addr) { return *addr; }
} // namespace esphome
