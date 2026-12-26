#include "line_release_esp8266.h"

#if defined(USE_ESP8266) && !defined(PROTOCOL_DRYCONTACT)

#include <Arduino.h>
#include <esp8266_peri.h>

#include "esphome/core/hal.h"

extern "C" {
#include <ets_sys.h>
}

namespace esphome::ratgdo {

// Longer than what goes out at once, which an interrupt can stretch a little
#ifdef PROTOCOL_SECPLUSV1
static constexpr uint32_t RELEASE_AFTER_MS = 15;  // a byte: 11 bits of 833 us, 9.2 ms
#else
static constexpr uint32_t RELEASE_AFTER_MS = 30;  // a packet: 19 bytes of 1.04 ms, 19.8 ms
#endif
// timer1 counts the 80 MHz peripheral clock divided by 16
static constexpr uint32_t TICKS_PER_MS = 5000;
static constexpr uint32_t TIMER_ON = (1 << TCTE) | (TIM_DIV16 << TCPD);

static uint32_t tx_mask = 0;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

static void IRAM_ATTR release_line() { GPOC = tx_mask; }

void LineRelease::setup(const InternalGPIOPin *tx_pin) {
  tx_mask = 1UL << tx_pin->get_pin();
  T1C = 0;
  ETS_FRC_TIMER1_NMI_INTR_ATTACH(release_line);
}

LineRelease::LineRelease() {
  T1C = TIMER_ON;
  T1L = RELEASE_AFTER_MS * TICKS_PER_MS;
  T1I = 0;
  TEIE |= TEIE1;
}

LineRelease::~LineRelease() {
  TEIE &= ~TEIE1;
  T1C = 0;
  T1I = 0;
}

}  // namespace esphome::ratgdo

#endif  // USE_ESP8266 && !PROTOCOL_DRYCONTACT
