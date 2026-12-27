#pragma once

#include "esphome/core/defines.h"

#include <cstdint>

namespace esphome::ratgdo {

// Releases the opener's line when the chip hangs while ratgdo holds it: while Security+ 1.0 sends a byte, or during a
// dry contact press. The line otherwise stays held for about 8 s, until the hardware watchdog resets the chip, and
// the opener can take that as a press, or as a held wall button. timer1 raises a non-maskable interrupt, which runs in
// a hang with the interrupts off too.
class LineRelease {
 public:
  // The longest time the timer can count
  static constexpr uint32_t MAX_MS = 1600;
#ifdef RATGDO_USE_LINE_RELEASE
  static void setup();
  static void arm(uint32_t release_after_ms);
  static void disarm();
#else
  static void setup() {}
  static void arm(uint32_t) {}
  static void disarm() {}
#endif
};

}  // namespace esphome::ratgdo
