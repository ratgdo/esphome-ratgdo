#include "line_release_esp8266.h"

#ifdef RATGDO_USE_LINE_RELEASE

#include <Arduino.h>
#include <esp8266_peri.h>

#include "esphome/core/hal.h"

extern "C" {
#include <ets_sys.h>
}

namespace esphome::ratgdo {

static constexpr uint32_t RELEASE_AFTER_MS = 15;
// Start, 8 data, parity and stop bits. An interrupt can stretch a byte a little, and it must not be cut off
static constexpr uint32_t BYTE_MS = (10 + RATGDO_UART_PARITY_BITS) * 1000 / RATGDO_UART_BAUD_RATE;
static_assert(RELEASE_AFTER_MS >= BYTE_MS + 5);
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

#endif  // RATGDO_USE_LINE_RELEASE
