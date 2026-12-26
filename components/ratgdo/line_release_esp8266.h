#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/gpio.h"

namespace esphome::ratgdo {

// Releases the opener's line when the chip hangs while ratgdo sends a byte. A hang with TX HIGH otherwise holds
// the line low for about 8 s, until the hardware watchdog resets the chip, and the opener can take that as a press
// of the wall button. timer1 raises a non-maskable interrupt, which runs in a hang with the interrupts off too.
#ifdef RATGDO_USE_LINE_RELEASE
class LineRelease {
 public:
  // Holds the timer armed while a byte goes out
  LineRelease();
  ~LineRelease();
  LineRelease(const LineRelease &) = delete;
  LineRelease &operator=(const LineRelease &) = delete;

  static void setup(const InternalGPIOPin *tx_pin);
};
#else
class LineRelease {
 public:
  LineRelease() {}
  ~LineRelease() {}
  static void setup(const InternalGPIOPin *) {}
};
#endif

}  // namespace esphome::ratgdo
