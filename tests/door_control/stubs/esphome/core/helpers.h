#pragma once
// Stand-in for esphome/core/helpers.h: only what DoorControl and the protocol door classes use.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#define ESPHOME_ALWAYS_INLINE __attribute__((always_inline))

namespace esphome {
template<typename T> T clamp(T value, T min, T max) { return std::clamp(value, min, max); }
constexpr uint16_t encode_uint16(uint8_t msb, uint8_t lsb) { return (static_cast<uint16_t>(msb) << 8) | lsb; }
// For preferences_rtc.h, whose records from older RP2 firmware use them; no test does
template<typename T> constexpr std::array<uint8_t, sizeof(T)> decode_value(T) { return {}; }
constexpr uint8_t xor_bytes(const uint8_t *, size_t, uint8_t init = 0) { return init; }
// ESPHome's hash of a preference's name, at compile time
constexpr uint32_t FNV1_OFFSET_BASIS = 2166136261U;
constexpr uint32_t fnv1_hash_extend(uint32_t hash, const char *str) {
  for (; *str != '\0'; str++) {
    hash = (hash * 16777619U) ^ static_cast<uint8_t>(*str);
  }
  return hash;
}
template<unsigned BITS> constexpr int32_t sign_extend(uint32_t value) {
  return static_cast<int32_t>(value << (32 - BITS)) >> (32 - BITS);
}
// Nothing interrupts a test
class InterruptLock {
 public:
  InterruptLock() {}
  ~InterruptLock() {}
};
// ESPHome's, over snprintf: appends at pos, returns the new position capped at size
template<typename... Args>
inline size_t buf_append_printf(char *buf, size_t size, size_t pos, const char *fmt, Args... args) {
  if (pos >= size) {
    return size;
  }
  const int written = std::snprintf(buf + pos, size - pos, fmt, args...);
  return written < 0 ? pos : std::min(pos + static_cast<size_t>(written), size);
}
// ESPHome's, with its default separator: "55.01.00"
constexpr size_t format_hex_pretty_size(size_t byte_count) { return byte_count * 3; }
inline char *format_hex_pretty_to(char *buf, const uint8_t *data, size_t length) {
  for (size_t i = 0; i < length; i++) {
    std::snprintf(buf + 3 * i, 3, "%02X", data[i]);
    if (i + 1 < length) {
      buf[3 * i + 2] = '.';
    }
  }
  return buf;
}
}  // namespace esphome
