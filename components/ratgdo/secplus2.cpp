
#ifdef PROTOCOL_SECPLUSV2

#include "secplus2.h"
#include "ratgdo.h"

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
#ifndef USE_ESP8266
static constexpr uint32_t BAUD_RATE = 9600;  // the ESP8266's is in the board YAML
#endif

void Secplus2::setup(RATGDOComponent *ratgdo, InternalGPIOPin *rx_pin, InternalGPIOPin *tx_pin) {
  this->ratgdo_ = ratgdo;
  this->rx_pin_ = rx_pin;

#ifdef USE_ESP8266
  this->uart_.begin(ratgdo->get_uart(), rx_pin, tx_pin);
#else
  this->uart_.begin(BAUD_RATE, RATGDO_UART_8N1, rx_pin->get_pin(), tx_pin->get_pin(), true);
#endif

  this->last_status_ms_ = this->loop_time_();
  this->start_status_watchdog_();
}

void Secplus2::wake_loop_() { App.wake_loop_threadsafe(); }

void Secplus2::receive_() {
  auto cmd = this->read_command_();
  if (cmd) {
    this->handle_command_(*cmd);
  }
}

void Secplus2::dump_config() {
  ESP_LOGCONFIG(TAG,
                "  Rolling Code Counter: %" PRIu32 "\n"
                "  Client ID: %" PRIu32 "\n"
                "  Protocol: SEC+ v2",
                *this->rolling_code_counter_, this->client_id_);
}

void Secplus2::on_shutdown() { this->uart_.on_shutdown(); }

void Secplus2::sync_helper_() {
  // Queues a query for every value still unknown
  if (!this->sync_pass_()) {
    return;
  }

  // not synced in time, notify failure
  if (millis() - this->sync_start_ > SYNC_TIMEOUT_MS) {
    ESP_LOGW(TAG, "Triggering sync failed actions.");
    this->ratgdo_->sync_failed = true;
  } else {
    if (this->sync_tries_ % SYNC_TRIES_PER_DELAY == 0) {
      this->sync_delay_ += this->sync_delay_ / 2;
    }
    this->sync_tries_++;
    // Capture only this so the callback stays within the scheduler's inline storage
    this->ratgdo_->set_timeout(TIMEOUT_SYNC, this->sync_delay_, [this]() { this->sync_helper_(); });
  };
}

void Secplus2::sync() {
  this->ratgdo_->cancel_timeout(TIMEOUT_SYNC);
  this->sync_start_ = millis();
  this->sync_delay_ = SYNC_DELAY_START_MS;
  this->sync_tries_ = 0;
  this->sync_started();
  this->sync_helper_();
  this->sync_ttc();
}

void Secplus2::start_status_watchdog_() {
  this->ratgdo_->set_interval(INTERVAL_STATUS_WATCHDOG, STATUS_WATCHDOG_POLL, [this]() {
    // Rollover-safe: unsigned subtraction wraps correctly across millis() overflow.
    const uint32_t now = this->loop_time_();
    if (static_cast<uint32_t>(now - this->last_status_ms_) > STATUS_WATCHDOG_TIMEOUT) {
      ESP_LOGW(TAG, "No status received in 6 minutes, querying status");
      this->query_status();
      this->last_status_ms_ = now;
    }
  });
}

void Secplus2::print_packet_(const esphome::LogString *prefix, const WirePacket &packet) const {
  constexpr size_t hex_size = format_hex_pretty_size(PACKET_LENGTH);
  char hex_buf[hex_size];
  ESP_LOGD(TAG, "%s: [%s]", LOG_STR_ARG(prefix), format_hex_pretty_to(hex_buf, packet, PACKET_LENGTH));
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

void Secplus2::handle_command_(const Command &cmd) {
  ESP_LOG1(TAG, "Handle command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type())));

  if (cmd.type() == CommandType::STATUS) {
    this->last_status_ms_ = this->loop_time_();
    this->status_received_(cmd);
    if (to_DoorState(cmd.nibble(), DoorState::UNKNOWN) == DoorState::CLOSED) {
      this->ratgdo_->close_refused = CloseRefusedState::NO;  // the OBST_2 that says so is sent once and may be lost
    }
  } else if (cmd.type() == CommandType::LIGHT) {
    this->ratgdo_->received(to_LightAction(cmd.nibble(), LightAction::UNKNOWN));
  } else if (cmd.type() == CommandType::MOTOR_ON) {
    this->ratgdo_->received(MotorState::ON);
    this->motor_on_received_();
  } else if (cmd.type() == CommandType::DOOR_ACTION) {
    auto button_state = (cmd.byte1 & 1) == DOOR_BUTTON_PRESSED ? ButtonState::PRESSED : ButtonState::RELEASED;
    this->ratgdo_->received(button_state);
  } else if (cmd.type() == CommandType::MOTION) {
    this->ratgdo_->received(MotionState::DETECTED);
  } else if (cmd.type() == CommandType::OPENINGS || cmd.type() == CommandType::PAIRED_DEVICES) {
    this->count_received_(cmd);
  } else if (cmd.type() == CommandType::BATTERY_STATUS) {
    this->battery_received_(cmd.byte1);
  } else if (cmd.type() == CommandType::OBST_1) {
    this->beam_received_(cmd.byte2);
  } else if (cmd.type() == CommandType::OBST_2) {
    this->ratgdo_->close_refused = (cmd.byte2 & CLOSE_REFUSED) != 0 ? CloseRefusedState::YES : CloseRefusedState::NO;
  } else {
    this->ttc_received_(cmd);  // ignores anything not TTC
  }

  ESP_LOG1(TAG, "Done handle command: %s", LOG_STR_ARG(CommandType_to_string(cmd.type())));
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
  auto now = micros();

  while (micros() - now < LINE_QUIET_US) {
    if (this->rx_pin_->digital_read()) {
      return false;  // a collision: Secplus2Door retries on a later loop()
    }
    delayMicroseconds(LINE_CHECK_US);
  }

  // Encoded now, with the code Secplus2Door picked as it goes out
  WirePacket packet;
  this->encode_packet_(cmd, rolling_code, packet);
  this->print_packet_(LOG_STR("Sending packet"), packet);

  this->uart_.transmit_secplus2_preamble();
  this->uart_.write(packet, PACKET_LENGTH);
  return true;
}

void Secplus2::increment_rolling_code_counter_(int delta) {
  this->rolling_code_counter_ = (*this->rolling_code_counter_ + delta) & ROLLING_CODE_MASK;
}

void Secplus2::set_rolling_code_counter(uint32_t counter) {
  ESP_LOGV(TAG, "Set rolling code counter to %" PRIu32, counter);
  this->rolling_code_counter_ = counter;
}

void Secplus2::set_client_id(uint32_t client_id) { this->client_id_ = client_id; }

}  // namespace esphome::ratgdo::secplus2

// Secplus2's command queue, door commands and status decoding (secplus2_command_queue.h,
// secplus2_door.h); they use TAG above
#define RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL
#include "secplus2_command_queue_impl.h"
#define RATGDO_SECPLUS2_DOOR_IMPL
#include "secplus2_door_impl.h"
// Secplus2's packet reader (secplus2_receive.h)
#define RATGDO_SECPLUS2_RECEIVE_IMPL
#include "secplus2_receive_impl.h"
#define RATGDO_SECPLUS2_TTC_IMPL
#include "secplus2_ttc_impl.h"

namespace esphome::ratgdo::secplus2 {
template class Secplus2Door<Secplus2>;
template class Secplus2Receive<Secplus2>;
template class Secplus2Ttc<Secplus2>;
}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
