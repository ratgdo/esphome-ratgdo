#pragma once

#include "esphome/core/defines.h"

#ifndef PROTOCOL_DRYCONTACT

#include "ratgdo_uart.h"

namespace esphome::ratgdo {

// The line to the opener, a base of both Security+ classes
class SecplusUart {
 public:
#ifdef USE_ESP8266
  void set_uart(uart::UARTComponent *uart) { this->uart_.set_uart_parent(uart); }
#endif
  void on_shutdown(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) { this->uart_.on_shutdown(rx_pin, tx_pin); }

 protected:
  RatgdoUART uart_;
};

}  // namespace esphome::ratgdo

#endif  // PROTOCOL_DRYCONTACT
