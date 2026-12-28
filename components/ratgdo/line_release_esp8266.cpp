#include "line_release_esp8266.h"

#ifdef RATGDO_USE_LINE_RELEASE

#include <Arduino.h>
#include <esp8266_peri.h>

#include "esphome/core/hal.h"

extern "C" {
#include <ets_sys.h>
}

namespace esphome::ratgdo {

// timer1 counts the 80 MHz peripheral clock divided by 16, down from at most 23 bits
static constexpr uint32_t TICKS_PER_MS = 5000;
static_assert(LineRelease::MAX_MS * TICKS_PER_MS < (1 << 23));
static constexpr uint32_t TIMER_ON = (1 << TCTE) | (TIM_DIV16 << TCPD);

static void IRAM_ATTR release_line() {
  GPOC = RATGDO_LINE_RELEASE_LOW;
  if constexpr (RATGDO_LINE_RELEASE_HIGH != 0) {
    GPOS = RATGDO_LINE_RELEASE_HIGH;
  }
}

void LineRelease::setup() {
  T1C = 0;
  ETS_FRC_TIMER1_NMI_INTR_ATTACH(release_line);
}

void LineRelease::arm(uint32_t release_after_ms) {
  T1C = TIMER_ON;
  T1L = release_after_ms * TICKS_PER_MS;
  T1I = 0;
  TEIE |= TEIE1;
}

void LineRelease::disarm() {
  TEIE &= ~TEIE1;
  T1C = 0;
  T1I = 0;
}

}  // namespace esphome::ratgdo

#endif  // RATGDO_USE_LINE_RELEASE
