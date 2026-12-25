#pragma once

// Definitions for Secplus1Receive (secplus1_receive.h). secplus1.cpp defines
// RATGDO_SECPLUS1_RECEIVE_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and millis().
// Host supplies uart_ (available() and read()), print_rx_packet_() and decode_packet_().

#ifdef RATGDO_SECPLUS1_RECEIVE_IMPL

#include "secplus1_receive.h"

namespace esphome::ratgdo::secplus1 {

template<typename Host> optional<RxCommand> Secplus1Receive<Host>::end_rx_packet_(uint8_t second_byte) {
  const RxPacket packet = {this->rx_first_byte_, second_byte};
  this->rx_first_byte_ = 0;
  this->host_()->print_rx_packet_(packet);
  return this->host_()->decode_packet_(packet);
}

template<typename Host> optional<RxCommand> Secplus1Receive<Host>::read_command_() {
  auto &uart = this->host_()->uart_;
  while (uart.available()) {
    uint8_t ser_byte = uart.read();
    this->last_rx_ = millis();
#ifdef USE_ESP8266
    if (this->is_echo_(ser_byte))
      continue;
#endif

    char hex[format_hex_pretty_size(1)];
    if (ser_byte < FIRST_COMMAND_BYTE || ser_byte > LAST_COMMAND_BYTE) {
      if (this->rx_first_byte_ != 0) {
        return this->end_rx_packet_(ser_byte);
      }
      ESP_LOG1(TAG, "Ignoring byte [%s]", format_hex_pretty_to(hex, &ser_byte, 1));
      continue;
    }

    // A command byte always starts a packet, even in the middle of another
    if (this->rx_first_byte_ != 0) {
      ESP_LOG1(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->rx_first_byte_, 1));
    }
    this->rx_first_byte_ = ser_byte;
    if (is_one_byte_packet(ser_byte)) {
      return this->end_rx_packet_(0);
    }
  }

  if (this->rx_first_byte_ != 0 && millis() - this->last_rx_ > PARTIAL_PACKET_TIMEOUT_MS) {
    // discard the partial packet so we can read the following packet correctly
    char hex[format_hex_pretty_size(1)];
    ESP_LOGW(TAG, "Discard incomplete packet: [%s ...]", format_hex_pretty_to(hex, &this->rx_first_byte_, 1));
    this->rx_first_byte_ = 0;
  }

  return {};
}

#ifdef USE_ESP8266
template<typename Host> void Secplus1Receive<Host>::expect_echo_(uint8_t byte) {
  // Bytes already waiting are read before the echo
  const int waiting = this->host_()->uart_.available();
  this->echo_after_ = waiting > UINT8_MAX ? UINT8_MAX : waiting;
  // EspSoftwareSerial kept receive off while sending all but the polls, so their echo was never read;
  // drop it here the same way
  this->echo_byte_ = is_poll(byte) ? 0 : byte;
}

template<typename Host> bool Secplus1Receive<Host>::is_echo_(uint8_t ser_byte) {
  // The write blocks until sent, so on this half-duplex line the echo is the first byte read after those already
  // waiting, however late the loop reads it. 0 marks no pending echo; a received 0x00 is a real reply.
  if (this->echo_byte_ == 0)
    return false;
  if (this->echo_after_ > 0) {
    this->echo_after_--;
    return false;
  }
  bool echo = ser_byte == this->echo_byte_;
  this->echo_byte_ = 0;
  return echo;
}
#endif

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_RECEIVE_IMPL
