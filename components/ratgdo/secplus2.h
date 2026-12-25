#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/optional.h"
#include "ratgdo_uart.h"

#include "common.h"
#include "observable.h"
#include "ratgdo_state.h"
#include "secplus2_door.h"
#include "secplus2_receive.h"
#include "secplus2_ttc.h"

namespace esphome::ratgdo {
class RATGDOComponent;
}

namespace esphome::ratgdo::secplus2 {

static constexpr uint32_t STATUS_WATCHDOG_TIMEOUT = 360000;  // 6 min. status updates are normally every ~5 min
static constexpr uint32_t STATUS_WATCHDOG_POLL = 60000;      // check once per minute
// sync() asks again and again for what is still unknown and gives up after SYNC_TIMEOUT_MS. The wait
// between two tries starts from SYNC_DELAY_START_MS and grows by half before every SYNC_TRIES_PER_DELAY
// tries, the first ones included
static constexpr uint32_t SYNC_TIMEOUT_MS = 30000;
static constexpr uint32_t SYNC_DELAY_START_MS = 500;
static constexpr uint8_t SYNC_TRIES_PER_DELAY = 3;
// The line has to be quiet this long before a packet goes out, looked at every LINE_CHECK_US
static constexpr uint32_t LINE_QUIET_US = 1300;
static constexpr uint32_t LINE_CHECK_US = 100;
static constexpr uint32_t ROLLING_CODE_MASK = 0xfffffff;  // 28 bits

// Test for #178, set from the YAML: what ratgdo's packets have in common with a wall control's
static constexpr uint8_t TEST_FULL_ID = 1;     // the sender fills all 36 bits of the fixed code, GET_STATUS has byte2 1
static constexpr uint8_t TEST_LONG_PULSE = 2;  // the low pulse before a packet is TEST_PULSE_US long
static constexpr uint16_t PREAMBLE_DURATION_US = 1300;
static constexpr uint16_t TEST_PULSE_US = 5000;
static constexpr uint64_t TEST_ID_TOP = 0x505a000000;  // the 12 bits above the client ID, but for the command's
static constexpr uint32_t TEST_WALL_CONTROL = 0x934;   // the end of an 880LMW's ID
inline uint8_t test_variant{0};                        // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

class Secplus2 final : public Secplus2Door<Secplus2>, public Secplus2Receive<Secplus2>, public Secplus2Ttc<Secplus2> {
  friend class Secplus2Door<Secplus2>;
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
  // Inline: an idle pass makes one driver call for buffered bytes, as main does
  void loop() {
    // Mid-message, read_command_() also drops a packet whose rest never came
    const bool rx = this->flags_.rx_reading_msg || this->uart_.available();
    if (this->send_pass_(this->loop_time_(), rx) && rx) {
      this->receive_();
    }
  }
  void dump_config();
  void on_shutdown();

  void sync();

  void set_rolling_code_counter(uint32_t counter);
  SingleObservable<uint32_t> &rolling_code_counter() { return this->rolling_code_counter_; }
  void set_client_id(uint32_t client_id);

  // methods not used by secplus2
  void set_discrete_open_pin(InternalGPIOPin *pin) {}
  void set_discrete_close_pin(InternalGPIOPin *pin) {}
  void set_discrete_controls(bool discrete) {}

 protected:
  // Secplus2Door's hooks
  bool packet_due_(const Command &cmd) { return this->ttc_send_due_(cmd); }
  void packet_sent_(const Command &cmd) { this->ttc_packet_sent_(cmd); }
  void queue_flushed_() { this->ttc_queue_flushed_(); }
  void other_packet_received_(const Command &cmd) { this->ttc_received_(cmd); }

  void increment_rolling_code_counter_(int delta = 1);

  void receive_();

  // The sender of ratgdo's LIGHT packets, see WALL_CONTROL_ID_BASE
  uint32_t light_client_id_() const { return this->client_id_ - CLIENT_ID_BASE + WALL_CONTROL_ID_BASE; }
  uint64_t test_sender_() const { return TEST_ID_TOP | (this->client_id_ - CLIENT_ID_BASE + TEST_WALL_CONTROL); }
  void encode_packet_(Command command, uint32_t rolling_code, WirePacket &packet);
  bool transmit_packet_(const Command &cmd, uint32_t rolling_code);
  uint32_t rolling_code_() const { return *this->rolling_code_counter_; }
  void wake_loop_();
  // Commands are queued and sent from loop() or scheduler callbacks, where this is current
  uint32_t loop_time_() const { return App.get_loop_component_start_time(); }

  void print_packet_(const esphome::LogString *prefix, const WirePacket &packet) const;
  optional<Command> decode_packet_(const WirePacket &packet) const;

  void sync_helper_();
  void start_status_watchdog_();

  // Pointers (4-byte aligned)
  InternalGPIOPin *rx_pin_;
  RATGDOComponent *ratgdo_;

  // 4-byte members
  uint32_t client_id_{CLIENT_ID_BASE};  // the fixed code's low 32 bits, but for LIGHT
  uint32_t rx_msg_start_{0};
  uint32_t rx_last_read_{0};
  uint32_t last_status_ms_{0};
  uint32_t sync_start_{0};
  uint32_t sync_delay_{0};

  // Larger structures
  SingleObservable<uint32_t> rolling_code_counter_{0};
  RatgdoUART uart_;

  // 19-byte array
  WirePacket rx_packet_;

  // Small members at the end
  uint16_t rx_byte_count_{0};
  uint8_t sync_tries_{0};
  struct {
    uint8_t rx_reading_msg : 1;
    uint8_t reserved : 7;  // Reserved for future use
  } flags_{0};
};
}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
