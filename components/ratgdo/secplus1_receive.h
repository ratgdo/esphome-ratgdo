#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/helpers.h"
#include "esphome/core/optional.h"
#include "secplus1_door.h"

#include <cstdint>

namespace esphome::ratgdo::secplus1 {

static const uint8_t RX_LENGTH = 2;
using RxPacket = uint8_t[RX_LENGTH];
// A packet arrives in about 20 ms: this long after its last byte, the rest is not coming
static constexpr uint32_t PARTIAL_PACKET_TIMEOUT_MS = 100;

// The packet reader of Secplus1: the bytes the UART has buffered, put together into packets.
// Split out so unit tests can build it against a fake host, as Secplus1Door is. Host is the class
// that derives from this one (CRTP): Secplus1 on the device. The definitions are in
// secplus1_receive_impl.h, compiled once in secplus1.cpp.
template<typename Host> class Secplus1Receive {
 protected:
  optional<RxCommand> read_command_();
  // second_byte completes the packet: decodes it, ready for the next one
  optional<RxCommand> end_rx_packet_(uint8_t second_byte);
  // For a command byte (FIRST_COMMAND_BYTE or above): these come with no second byte; it is stored as 0
  static bool is_one_byte_packet(uint8_t byte) {
    return byte == static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS_0x37) ||
           byte <= static_cast<uint8_t>(CommandType::TOGGLE_LOCK_RELEASE);
  }
#ifdef USE_ESP8266
  // byte is about to be sent, and the line echoes it
  inline void ESPHOME_ALWAYS_INLINE expect_echo_(uint8_t byte);
  bool is_echo_(uint8_t ser_byte);
#endif

  Host *host_() { return static_cast<Host *>(this); }

  uint32_t last_rx_{0};
  uint8_t rx_first_byte_{0};  // of the packet being read, 0 for none
#ifdef USE_ESP8266
  uint8_t echo_byte_{0};   // last sent byte whose echo is dropped, 0 for none
  uint8_t echo_after_{0};  // unread bytes received before that send, read before the echo
#endif
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
