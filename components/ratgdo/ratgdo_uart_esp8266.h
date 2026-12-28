#pragma once

#include "esphome/core/defines.h"

// esphome.h includes every header; dry contact builds have no uart: block
#if defined(USE_ESP8266) && !defined(PROTOCOL_DRYCONTACT)

#include "esphome/components/uart/uart.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "line_release_esp8266.h"

namespace esphome::ratgdo {

// Included through ratgdo_uart.h, which has the preamble times.
// ESPHome's software UART from the board yaml's uart: block, which sets the baud rate, parity, inversion and auto
// baud, and wakes the main loop on received bytes.
class RatgdoUART : public uart::UARTDevice {
 public:
  // The uart: block sets both pins up
  void begin(InternalGPIOPin *, InternalGPIOPin *) { LineRelease::setup(); }

  void write(uint8_t data) {
    LineRelease::arm(RELEASE_AFTER_MS);
    this->write_byte(data);
    LineRelease::disarm();
  }
  void write(const uint8_t *data, size_t len) { this->write_array(data, len); }

  void on_shutdown(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
    // Hold TX low through the restart: a released pin can float high, which holds the opener's
    // line low and shuts off the wall control
    tx_pin->digital_write(tx_pin->is_inverted());  // low on the pin either way
    tx_pin->pin_mode(gpio::FLAG_OUTPUT);
    rx_pin->pin_mode(gpio::FLAG_INPUT);
  }

#ifdef PROTOCOL_SECPLUSV2
  void transmit_secplus2_preamble() {
    this->parent_->set_tx_break(true);
    delayMicroseconds(PREAMBLE_DURATION_US);
    this->parent_->set_tx_break(false);
    delayMicroseconds(PREAMBLE_MARK_US);
  }
#endif

 protected:
  static constexpr uint32_t RELEASE_AFTER_MS = 15;
  // Start, 8 data, parity and stop bits. An interrupt can stretch a byte a little, and it must not be cut off
  static constexpr uint32_t BYTE_MS = (10 + RATGDO_UART_PARITY_BITS) * 1000 / RATGDO_UART_BAUD_RATE;
  static_assert(RELEASE_AFTER_MS >= BYTE_MS + 5);
};

}  // namespace esphome::ratgdo

#endif
