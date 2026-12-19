#pragma once
// Stand-in for esphome/core/helpers.h: only what DoorControl and Secplus2Door use.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

namespace esphome {
template <typename T>
T clamp(T value, T min, T max) { return std::clamp(value, min, max); }

// StaticRingBuffer, copied at build time from the installed esphome package's
// esphome/core/helpers.h by door.py (static_ring_buffer()), so it is the real class
#include "static_ring_buffer.h"
} // namespace esphome
