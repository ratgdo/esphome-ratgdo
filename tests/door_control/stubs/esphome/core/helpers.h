#pragma once
// Stand-in for esphome/core/helpers.h: only what DoorControl and Secplus2Door use.
#include <algorithm>
#include <cstdint>

namespace esphome {
template <typename T>
T clamp(T value, T min, T max) { return std::clamp(value, min, max); }
constexpr uint16_t encode_uint16(uint8_t msb, uint8_t lsb) { return (static_cast<uint16_t>(msb) << 8) | lsb; }
} // namespace esphome
