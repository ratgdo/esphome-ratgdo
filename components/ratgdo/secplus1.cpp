
#ifdef PROTOCOL_SECPLUSV1

#include "secplus1.h"
#include "ratgdo.h"

#include "common.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo::secplus1 {

using namespace scheduler_ids;
ESPHOME_LOG_TAG(TAG, "ratgdo_secplus1");
#ifndef USE_ESP8266
static constexpr uint32_t BAUD_RATE = 1200;  // the ESP8266's is in the board YAML
#endif
// Without a door state this long after sync() started, the sync failed. An emulated wall panel has asked
// for it by then: its first byte goes out up to two checks after the search, its first poll in the burst
static constexpr uint32_t SYNC_TIMEOUT_MS = 45000;
static_assert(SYNC_TIMEOUT_MS > PANEL_SEARCH_MS + 2 * PANEL_CHECK_MS + SECPLUS1_POLLS_START * EMULATION_SLOT_MS);

void Secplus1::setup(RATGDOComponent *ratgdo, InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
  this->ratgdo_ = ratgdo;

#ifdef USE_ESP8266
  this->uart_.begin(ratgdo->get_uart(), rx_pin, tx_pin);
#else
  this->uart_.begin(BAUD_RATE, RATGDO_UART_8E1, rx_pin->get_pin(), tx_pin->get_pin(), true);
#endif

  // The bus may be mid-message when ratgdo starts listening; count the start as a byte heard,
  // so the first transmit also waits for the bus to go quiet
  this->last_rx_ = millis();
}

void Secplus1::loop() {
  auto rx_cmd = this->read_command_();
  if (rx_cmd) {
    this->handle_command_(rx_cmd.value());
  }
  this->transmit_if_due_();
  this->button_loop();
}

void Secplus1::dump_config() {
  ESP_LOGCONFIG(TAG, "  Protocol: SEC+ v1");
#ifdef RATGDO_FORCE_WALL_PANEL_EMULATION
  ESP_LOGCONFIG(TAG, "  Wall panel emulation: always");
#elif defined(RATGDO_NO_WALL_PANEL_EMULATION)
  ESP_LOGCONFIG(TAG, "  Wall panel emulation: never");
#endif
}

void Secplus1::on_shutdown() { this->uart_.on_shutdown(); }

void Secplus1::sync() {
  this->start_wall_panel_search();

  this->ratgdo_->set_timeout(SYNC_TIMEOUT_MS, [this] {
    if (this->door_state_ == DoorState::UNKNOWN) {
      ESP_LOGW(TAG, "Triggering sync failed actions.");
      this->ratgdo_->sync_failed = true;
    }
  });
}

void Secplus1::print_rx_packet_(const RxPacket &packet) const {
  constexpr size_t hex_size = format_hex_pretty_size(RX_LENGTH);
  char hex[hex_size];
  ESP_LOG1(TAG, "Received packet: [%s]", format_hex_pretty_to(hex, packet, RX_LENGTH));
}

optional<RxCommand> Secplus1::decode_packet_(const RxPacket &packet) const {
  CommandType cmd_type = to_CommandType(packet[0], CommandType::UNKNOWN);
  return RxCommand{cmd_type, packet[1]};
}

// unknown meaning of observed command-responses:
// 40 00 and 40 80
// 53 01
// C0 3F
// F8 3F
// FE 3F

void Secplus1::transmit_byte_(uint32_t value) {
#ifdef USE_ESP8266
  // Bytes already waiting are read before the echo
  int waiting = this->uart_.available();
  this->echo_after_ = waiting > UINT8_MAX ? UINT8_MAX : waiting;
#endif
  this->uart_.write(value);
  this->last_tx_ = millis();
#ifdef USE_ESP8266
  // The line echoes what we send. EspSoftwareSerial kept receive off while sending all but the query bytes, so
  // their echo was never read; drop it here the same way.
  bool query = value >= static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS) &&
               value <= static_cast<uint8_t>(CommandType::QUERY_OTHER_STATUS);
  this->echo_byte_ = query ? 0 : static_cast<uint8_t>(value);
#endif
  uint8_t byte_val = static_cast<uint8_t>(value);
  char hex[format_hex_pretty_size(1)];
  ESP_LOGD(TAG, "Sent byte: [%s]", format_hex_pretty_to(hex, &byte_val, 1));
}

}  // namespace esphome::ratgdo::secplus1

// Secplus1's door sequencing (secplus1_door.h); it uses TAG and the constants above
#define RATGDO_SECPLUS1_DOOR_IMPL
#include "secplus1_door_impl.h"
// Secplus1's packet reader (secplus1_receive.h)
#define RATGDO_SECPLUS1_RECEIVE_IMPL
#include "secplus1_receive_impl.h"
// Secplus1's transmit queue (secplus1_transmit.h)
#define RATGDO_SECPLUS1_TRANSMIT_IMPL
#include "secplus1_transmit_impl.h"

namespace esphome::ratgdo::secplus1 {
template class Secplus1Door<Secplus1>;
template class Secplus1Receive<Secplus1>;
template class Secplus1Transmit<Secplus1>;
}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
