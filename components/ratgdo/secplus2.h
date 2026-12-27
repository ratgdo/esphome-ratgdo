#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/optional.h"

#include "common.h"
#include "observable.h"
#include "ratgdo_state.h"
#include "secplus2_door.h"
#include "secplus2_receive.h"
#include "secplus2_transmit.h"
#include "secplus2_ttc.h"
#include "secplus_uart.h"

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::secplus2 {

static constexpr uint32_t STATUS_WATCHDOG_TIMEOUT = 360000;  // 6 min. status updates are normally every ~5 min
static constexpr uint32_t STATUS_WATCHDOG_POLL = 60000;      // check once per minute
// The line has to be quiet this long before a packet goes out, looked at every LINE_CHECK_US
static constexpr uint32_t LINE_QUIET_US = 1300;
static constexpr uint32_t LINE_CHECK_US = 100;
static constexpr uint32_t ROLLING_CODE_MASK = 0xfffffff;  // 28 bits

class Secplus2 final : public Secplus2Door<Secplus2>,
                       public Secplus2Receive<Secplus2>,
                       public Secplus2Ttc<Secplus2>,
                       public SecplusUart {
  friend class Secplus2Door<Secplus2>;
  friend class Secplus2Transmit<Secplus2>;
  friend class Secplus2Receive<Secplus2>;
  friend class Secplus2Ttc<Secplus2>;

 public:
  void setup_pins(InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
#ifndef USE_ESP8266  // the uart: block already set both pins up
    // TX is a low output before RatgdoUART::begin(), which relies on it
    tx_pin->setup();
    tx_pin->pin_mode(gpio::FLAG_OUTPUT);
    rx_pin->setup();
    rx_pin->pin_mode(gpio::FLAG_INPUT | gpio::FLAG_PULLUP);
#endif
  }
  void setup(RATGDOComponent *ratgdo, InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin);
  // Inline: an idle pass makes one driver call for buffered bytes
  void loop() {
    // Mid-message, read_command_() also drops a packet whose rest never came
    const bool rx = this->rx_byte_count_ != 0 || this->uart_.available();
    if (this->send_pass_(this->loop_time_(), rx) && rx) {
      this->receive_();
    }
  }
  void dump_config();

  void sync();

  void set_rolling_code_counter(uint32_t counter);
  auto &rolling_code_counter() { return this->rolling_code_counter_; }
  void set_client_id(uint32_t client_id);

 protected:
  void increment_rolling_code_counter_(int delta);

  void receive_();

  // The sender of ratgdo's LIGHT packets, see WALL_CONTROL_ID_BASE
  uint32_t light_client_id_() const { return this->client_id_ - CLIENT_ID_BASE + WALL_CONTROL_ID_BASE; }
  void encode_packet_(Command command, uint32_t rolling_code, WirePacket &packet);
  bool transmit_packet_(const Command &cmd, uint32_t rolling_code);
  uint32_t rolling_code_() const { return *this->rolling_code_counter_; }
  void wake_loop_();
  // Commands are queued and sent from loop() or scheduler callbacks, where this is current
  uint32_t loop_time_() const { return App.get_loop_component_start_time(); }

  void print_packet_(const esphome::LogString *prefix, const WirePacket &packet) const;
  optional<Command> decode_packet_(const WirePacket &packet) const;

  void start_status_watchdog_();

  // Pointers (4-byte aligned)
  RATGDOComponent *ratgdo_;

  // 4-byte members
  uint32_t client_id_{CLIENT_ID_BASE};  // the fixed code's low 32 bits, but for LIGHT
  uint32_t last_status_ms_{0};

  // Larger structures
  SingleObservable<uint32_t, RATGDO_ROLLING_CODE_COUNTER_OBSERVED> rolling_code_counter_{0};
};
}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
