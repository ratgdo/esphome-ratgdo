#pragma once

// Definitions for Secplus2Receive (secplus2_receive.h). secplus2.cpp defines
// RATGDO_SECPLUS2_RECEIVE_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and millis().
// Host supplies uart_ (available() and read()), print_packet_() and decode_packet_().

#ifdef RATGDO_SECPLUS2_RECEIVE_IMPL

#include "secplus2_receive.h"

namespace esphome::ratgdo::secplus2 {

template<typename Host> void Secplus2Receive<Host>::start_rx_packet_() {
  this->rx_packet_[0] = SYNC_BYTES[0];
  this->rx_packet_[1] = SYNC_BYTES[1];
  this->rx_packet_[2] = SYNC_BYTES[2];
  this->rx_byte_count_ = SYNC_LENGTH;
}

template<typename Host> void Secplus2Receive<Host>::wait_for_sync_() {
  this->rx_byte_count_ = 0;
  // The bytes of a sync sequence come one after another: nothing read before counts towards the next
  this->rx_msg_start_ = 0;
}

template<typename Host> optional<Command> Secplus2Receive<Host>::read_command_() {
  auto &uart = this->host_()->uart_;
  while (uart.available()) {
    uint8_t ser_byte = uart.read();
    this->rx_last_read_ = millis();
    const bool in_packet = this->rx_byte_count_ != 0;

    if (in_packet) {
      this->rx_packet_[this->rx_byte_count_++] = ser_byte;
    } else if (ser_byte != SYNC_BYTES[0] && ser_byte != SYNC_BYTES[1] && ser_byte != SYNC_BYTES[2]) {
      char hex[format_hex_pretty_size(1)];
      ESP_LOG1(TAG, "Ignoring byte (0): %s", format_hex_pretty_to(hex, &ser_byte, 1));
      this->wait_for_sync_();
      continue;
    }

    this->rx_msg_start_ = ((this->rx_msg_start_ << 8) | ser_byte) & SYNC_SEQUENCE_MASK;
    if (this->rx_msg_start_ == SYNC_SEQUENCE) {
      if (in_packet) {
        ESP_LOGD(TAG, "Sync sequence found mid-packet. Discarding %d bytes and restarting.",
                 this->rx_byte_count_ - SYNC_LENGTH);
      }
      this->start_rx_packet_();
    } else if (this->rx_byte_count_ == PACKET_LENGTH) {
      this->wait_for_sync_();
      this->host_()->print_packet_(LOG_STR("Received packet"), this->rx_packet_);
      return this->host_()->decode_packet_(this->rx_packet_);
    }
  }

  if (this->rx_byte_count_ != 0 && millis() - this->rx_last_read_ > PARTIAL_PACKET_TIMEOUT_MS) {
    // discard the partial packet so we can read the following packet correctly
    ESP_LOGW(TAG, "Discard incomplete packet, length: %d", this->rx_byte_count_);
    this->wait_for_sync_();
  }

  return {};
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_SECPLUS2_RECEIVE_IMPL
