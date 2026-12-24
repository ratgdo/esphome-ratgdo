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
// that derives from this one (CRTP): Secplus1 on the device. The state still lives in Host. The
// definitions are in secplus1_receive_impl.h, compiled once in secplus1.cpp.
template<typename Host> class Secplus1Receive {
 protected:
  optional<RxCommand> read_command_();
  void wait_for_packet_();  // no packet is being read: the next byte can start one
  // rx_packet_ is complete: decodes it, ready for the next one. Inline: read_command_() ends one in
  // three places, and the compiler shares their code
  inline optional<RxCommand> ESPHOME_ALWAYS_INLINE end_rx_packet_();
  // These bytes come with no second byte
  static inline bool ESPHOME_ALWAYS_INLINE is_one_byte_packet(uint8_t byte) {
    return byte == static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS_0x37) ||
           (byte >= static_cast<uint8_t>(CommandType::TOGGLE_DOOR_PRESS) &&
            byte <= static_cast<uint8_t>(CommandType::TOGGLE_LOCK_RELEASE));
  }
  // Ends a packet that is_one_byte_packet(): its second byte is stored as 0
  inline optional<RxCommand> ESPHOME_ALWAYS_INLINE end_one_byte_packet_();
#ifdef USE_ESP8266
  bool is_echo_(uint8_t ser_byte);
#endif

  Host *host_() { return static_cast<Host *>(this); }
};

}  // namespace esphome::ratgdo::secplus1

#endif  // PROTOCOL_SECPLUSV1
