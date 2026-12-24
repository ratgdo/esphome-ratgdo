#pragma once

// Definitions for Secplus2Receive (secplus2_receive.h). secplus2.cpp defines
// RATGDO_SECPLUS2_RECEIVE_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and millis().
// Host supplies uart_ (available() and read()), rx_packet_, rx_byte_count_, rx_msg_start_,
// rx_last_read_, flags_.rx_reading_msg, print_packet_() and decode_packet_().

#ifdef RATGDO_SECPLUS2_RECEIVE_IMPL

#include "secplus2_receive.h"

namespace esphome::ratgdo::secplus2 {

template<typename Host> void Secplus2Receive<Host>::start_rx_packet_() {
  this->host_()->rx_packet_[0] = SYNC_BYTES[0];
  this->host_()->rx_packet_[1] = SYNC_BYTES[1];
  this->host_()->rx_packet_[2] = SYNC_BYTES[2];
  this->host_()->rx_byte_count_ = SYNC_LENGTH;
}

template<typename Host> void Secplus2Receive<Host>::wait_for_sync_() {
  this->host_()->flags_.rx_reading_msg = false;
  this->host_()->rx_byte_count_ = 0;
  // The bytes of a sync sequence come one after another: nothing read before counts towards the next
  this->host_()->rx_msg_start_ = 0;
}

template<typename Host> optional<Command> Secplus2Receive<Host>::read_command_() {
  if (!this->host_()->flags_.rx_reading_msg) {
    while (this->host_()->uart_.available()) {
      uint8_t ser_byte = this->host_()->uart_.read();
      this->host_()->rx_last_read_ = millis();

      if (ser_byte != SYNC_BYTES[0] && ser_byte != SYNC_BYTES[1] && ser_byte != SYNC_BYTES[2]) {
        {
          char hex[format_hex_pretty_size(1)];
          ESP_LOG1(TAG, "Ignoring byte (%d): %s", this->host_()->rx_byte_count_,
                   format_hex_pretty_to(hex, &ser_byte, 1));
        }
        this->wait_for_sync_();
        continue;
      }
      this->host_()->rx_msg_start_ = ((this->host_()->rx_msg_start_ << 8) | ser_byte) & SYNC_SEQUENCE_MASK;
      this->host_()->rx_byte_count_++;

      // if we are at the start of a message, capture the next 16 bytes
      if (this->host_()->rx_msg_start_ == SYNC_SEQUENCE) {
        this->start_rx_packet_();
        this->host_()->flags_.rx_reading_msg = true;
        break;
      }
    }
  }
  if (this->host_()->flags_.rx_reading_msg) {
    while (this->host_()->uart_.available()) {
      uint8_t ser_byte = this->host_()->uart_.read();
      this->host_()->rx_last_read_ = millis();
      this->host_()->rx_packet_[this->host_()->rx_byte_count_] = ser_byte;
      this->host_()->rx_byte_count_++;

      this->host_()->rx_msg_start_ = ((this->host_()->rx_msg_start_ << 8) | ser_byte) & SYNC_SEQUENCE_MASK;
      if (this->host_()->rx_msg_start_ == SYNC_SEQUENCE) {
        ESP_LOGD(TAG, "Sync sequence found mid-packet. Discarding %d bytes and restarting.",
                 this->host_()->rx_byte_count_ - SYNC_LENGTH);
        this->start_rx_packet_();
        continue;
      }

      // ESP_LOG1(TAG, "Received byte (%d): %02X", this->host_()->rx_byte_count_, ser_byte);

      if (this->host_()->rx_byte_count_ == PACKET_LENGTH) {
        this->wait_for_sync_();
        this->host_()->print_packet_(LOG_STR("Received packet"), this->host_()->rx_packet_);
        return this->host_()->decode_packet_(this->host_()->rx_packet_);
      }
    }

    if (millis() - this->host_()->rx_last_read_ > PARTIAL_PACKET_TIMEOUT_MS) {
      // discard the partial packet so we can read the following packet correctly
      ESP_LOGW(TAG, "Discard incomplete packet, length: %d", this->host_()->rx_byte_count_);
      this->wait_for_sync_();
    }
  }

  return {};
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_SECPLUS2_RECEIVE_IMPL
