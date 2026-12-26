#pragma once
// Stand-in for esphome/core/hal.h: the clock is the test's simulated time.
#include <cstdint>
#include <cstring>  // the real progmem.h uses strlen and strncmp, which hal.h brings in on the device

#define PROGMEM
#define IRAM_ATTR
#define HOT

namespace esphome {
uint32_t millis();
uint32_t micros();
inline uint8_t progmem_read_byte(const uint8_t *addr) { return *addr; }
inline uint16_t progmem_read_uint16(const uint16_t *addr) { return *addr; }
inline void progmem_memcpy(void *dst, const void *src, size_t len) { std::memcpy(dst, src, len); }
}  // namespace esphome
