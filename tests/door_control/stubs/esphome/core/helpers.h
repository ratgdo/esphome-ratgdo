#pragma once
// Stand-in for esphome/core/helpers.h: only what DoorControl and Secplus2Door use.
#include <algorithm>

namespace esphome {
template <typename T>
T clamp(T value, T min, T max) { return std::clamp(value, min, max); }
} // namespace esphome
