
#ifdef PROTOCOL_SECPLUSV2

#include "secplus2.h"
#include "ratgdo.h"
#include "scheduler_ids.h"

#include "common.h"
#include "esphome/core/application.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

extern "C" {
#include "secplus.h"
}

namespace esphome::ratgdo::secplus2 {

using namespace scheduler_ids;

ESPHOME_LOG_TAG(TAG, "ratgdo_secplus2");

static uint32_t code_after(uint32_t code, uint32_t steps) { return (code + steps) & ROLLING_CODE_MASK; }

void Secplus2::setup(RATGDOComponent *ratgdo, InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
  this->ratgdo_ = ratgdo;

  this->uart_.begin(rx_pin, tx_pin);

  this->last_status_ms_ = this->loop_time_();
  this->start_status_watchdog_();
  this->load_light_code_();
}

void Secplus2::wake_loop_() { App.wake_loop_threadsafe(); }

void Secplus2::receive_() {
  auto cmd = this->read_command_();
  if (!cmd) {
    return;
  }
  ESP_LOG1(TAG, "Handle command: %s", LOG_STR_ARG(CommandType_to_string(cmd->type())));
  if (cmd->type() == CommandType::STATUS) {
    this->last_status_ms_ = this->loop_time_();
  }
  this->handle_command_(*cmd);
}

void Secplus2::dump_config() {
  ESP_LOGCONFIG(TAG,
                "  Rolling Code Counter: %" PRIu32 "\n"
                "  Client ID: %" PRIu32 "\n"
                "  Protocol: SEC+ v2",
                *this->rolling_code_counter_, this->client_id_);
}

void Secplus2::start_status_watchdog_() {
  this->ratgdo_->set_interval(INTERVAL_STATUS_WATCHDOG, STATUS_WATCHDOG_POLL, [this]() {
    const uint32_t now = this->loop_time_();
    if (now - this->last_status_ms_ > STATUS_WATCHDOG_TIMEOUT) {
      ESP_LOGW(TAG, "No status received in 6 minutes, querying status");
      this->query_status();
      this->last_status_ms_ = now;
    }
  });
}

void Secplus2::print_packet_(const esphome::LogString *prefix, const WirePacket &packet) const {
  ESP_LOGD_HEX(TAG, packet, PACKET_LENGTH, PACKET_LENGTH, "%s: [%s]", LOG_STR_ARG(prefix));
}

optional<Command> Secplus2::decode_packet_(const WirePacket &packet) const {
  uint32_t rolling = 0;
  uint64_t fixed = 0;
  uint32_t data = 0;

  int err = decode_wireline(packet, &rolling, &fixed, &data);
  if (err < 0) {
    ESP_LOGW(TAG, "Decode failed (parity error or invalid frame)");
    return {};
  }

  uint16_t cmd = ((fixed >> 24) & 0xf00) | (data & 0xff);
  data &= ~0xf000;  // clear parity nibble

  const auto sender = static_cast<uint32_t>(fixed);
  bool mine = sender == this->client_id_ || sender == this->light_client_id_();
  ESP_LOG1(TAG, "received%s rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32,
           mine ? LOG_STR_LITERAL(" mine") : LOG_STR_LITERAL(""), rolling, fixed, data);
  if (mine) {
    return {};
  }

  CommandType cmd_type = to_CommandType(cmd, CommandType::UNKNOWN);
  uint8_t nibble = (data >> 8) & 0xff;
  uint8_t byte1 = (data >> 16) & 0xff;
  uint8_t byte2 = (data >> 24) & 0xff;

  ESP_LOG1(TAG, "cmd=%03x (%s) byte2=%02x byte1=%02x nibble=%01x", cmd, LOG_STR_ARG(CommandType_to_string(cmd_type)),
           byte2, byte1, nibble);

  return Command{cmd_type, nibble, byte1, byte2};
}

void Secplus2::encode_packet_(Command command, uint32_t rolling_code, WirePacket &packet) {
  auto cmd = static_cast<uint64_t>(command.type());
  const uint32_t sender = command.type() == CommandType::LIGHT ? this->light_client_id_() : this->client_id_;
  uint64_t fixed = ((cmd & ~0xff) << 24) | sender;
  uint32_t data = encode_uint32(command.byte2, command.byte1, command.nibble(), static_cast<uint8_t>(cmd));

  ESP_LOG1(TAG, "Encode rolling=%07" PRIx32 " fixed=%010" PRIx64 " data=%08" PRIx32, rolling_code, fixed, data);
  encode_wireline(rolling_code, fixed, data, packet);
}

bool Secplus2::transmit_packet_(const Command &cmd, uint32_t rolling_code) {
  // Encoded before the check for a quiet line and logged after the send: between the two, another device could
  // start to send
  WirePacket packet;
  this->encode_packet_(cmd, rolling_code, packet);

  InternalGPIOPin *rx_pin = this->ratgdo_->input_gdo_pin();
  auto now = micros();

  while (micros() - now < LINE_QUIET_US) {
    if (rx_pin->digital_read()) {
      return false;  // a collision: Secplus2Transmit retries on a later loop()
    }
    delayMicroseconds(LINE_CHECK_US);
  }

  this->uart_.transmit_secplus2_preamble();
  this->uart_.write(packet, PACKET_LENGTH);
  this->print_packet_(LOG_STR("Sending packet"), packet);
  return true;
}

void Secplus2::increment_rolling_code_counter_(int delta) {
  this->rolling_code_counter_ = code_after(*this->rolling_code_counter_, delta);
}

void Secplus2::set_light_code_(uint32_t code) {
  this->light_code_ = code;
  this->light_code_pref_.save(&this->light_code_);
}

void Secplus2::increment_light_code_(uint32_t codes) { this->set_light_code_(code_after(this->light_code_, codes)); }

void Secplus2::rolling_code_sent_(CommandType type) {
  if (type != CommandType::LIGHT) {
    this->increment_rolling_code_counter_(1);
    return;
  }
  this->increment_light_code_(1);
}

void Secplus2::load_light_code_() {
  // Last of all saved values: on ESP8266 each takes the next place in flash, and the ones after a new one, Wi-Fi's
  // among them, would move and be lost by an update or by going back to an older release.
  // Not needed once ESPHome 2027.1.0 is the minimum, as it finds moved values (#1307)
  if (!App.is_setup_complete()) {
    this->ratgdo_->defer([this] { this->load_light_code_(); });
    return;
  }
  // As the encoder's KEY (door_encoder_impl.h): with another one the saved code is lost
  static constexpr uint32_t KEY = fnv1_hash_extend(FNV1_OFFSET_BASIS, "ratgdo_light_code");
  static_assert(KEY == 0x5b21d6b5);
  this->light_code_pref_ = global_preferences->make_preference<uint32_t>(KEY);
  this->light_code_pref_.load(&this->light_code_);  // none saved: it stays at the counter
  this->light_code_ = code_after(this->light_code_, LIGHT_CODES_WITHOUT_FLASH_WRITE);
}

void Secplus2::set_rolling_code_counter(uint32_t counter) {
  ESP_LOGV(TAG, "Set rolling code counter to %" PRIu32, counter);
  this->rolling_code_counter_ = counter;
  // Someone who raises it wants the opener to listen again, to LIGHT too. At boot the save goes nowhere:
  // load_light_code_() comes later
  if (counter > this->light_code_) {
    this->set_light_code_(counter);
  }
}

void Secplus2::set_client_id(uint32_t client_id) { this->client_id_ = client_id; }

}  // namespace esphome::ratgdo::secplus2

#define RATGDO_IMPL
// Secplus2's command queue and sending, door commands and packet handling (secplus2_command_queue.h,
// secplus2_transmit.h, secplus2_door.h); they use TAG above
#include "secplus2_command_queue_impl.h"
#include "secplus2_transmit_impl.h"
#include "secplus2_door_impl.h"
// Secplus2's packet reader (secplus2_receive.h)
#include "secplus2_receive_impl.h"
#include "secplus2_ttc_impl.h"

namespace esphome::ratgdo::secplus2 {
template class Secplus2Door<Secplus2>;
template class Secplus2Transmit<Secplus2>;
template class Secplus2Receive<Secplus2>;
template class Secplus2Ttc<Secplus2>;
}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
