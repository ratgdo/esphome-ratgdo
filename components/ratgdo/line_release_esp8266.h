#pragma once

#include "esphome/core/defines.h"

#if defined(USE_ESP8266) && !defined(PROTOCOL_DRYCONTACT)

#include <cstdint>

#include "esphome/core/gpio.h"

namespace esphome::ratgdo {

// Releases the opener's line when the chip hangs while ratgdo sends. A hang with TX HIGH otherwise holds
// the line low for about 8 s, until the hardware watchdog resets the chip, and the opener can take that as a press
// of the wall button. timer1 raises a non-maskable interrupt, which runs in a hang with the interrupts off too.
class LineRelease {
 public:
  // Holds the timer armed while a byte, a packet or its preamble goes out
  LineRelease();
  ~LineRelease();
  LineRelease(const LineRelease &) = delete;
  LineRelease &operator=(const LineRelease &) = delete;

  static void setup(const InternalGPIOPin *tx_pin);
};

}  // namespace esphome::ratgdo

#endif  // USE_ESP8266 && !PROTOCOL_DRYCONTACT
