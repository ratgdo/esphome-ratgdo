#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include <type_traits>
#include <utility>

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"

#include "common.h"
#include "observable.h"
#include "ratgdo_state.h"
#include "secplus1_door.h"
#include "secplus1_panel.h"
#include "secplus1_receive.h"
#include "secplus1_transmit.h"
#include "secplus_uart.h"

namespace esphome::ratgdo::secplus1 {

class Secplus1 final : public Secplus1Door<Secplus1>,
                       public Secplus1Panel<Secplus1>,
                       public Secplus1Receive<Secplus1>,
                       public SecplusUart,
                       public Secplus1Transmit<Secplus1> {
  friend class Secplus1Door<Secplus1>;
  friend class Secplus1Panel<Secplus1>;
  friend class Secplus1Receive<Secplus1>;
  friend class Secplus1Transmit<Secplus1>;

 public:
  void setup_pins(InternalGPIOPin *rx_pin, InternalGPIOPin *) {
#ifndef USE_ESP8266  // the uart: block already set both pins up
    // RatgdoUART::begin() drives TX low itself
    rx_pin->setup();
    rx_pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
#endif
  }
  void setup(RATGDOComponent *ratgdo, InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin);
  void loop();
  void dump_config();

  void sync();

 protected:
  void print_rx_packet_(const RxPacket &packet) const;

  void transmit_byte_(uint32_t value);
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
