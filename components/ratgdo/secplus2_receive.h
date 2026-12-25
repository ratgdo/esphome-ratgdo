#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "esphome/core/optional.h"
#include "secplus2_door.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

static const uint8_t PACKET_LENGTH = 19;
using WirePacket = uint8_t[PACKET_LENGTH];
// The sync sequence every packet starts with, as bytes and as rx_msg_start_ holds it
static constexpr uint8_t SYNC_BYTES[] = {0x55, 0x01, 0x00};
static constexpr uint8_t SYNC_LENGTH = sizeof(SYNC_BYTES);
static constexpr uint32_t SYNC_SEQUENCE = (SYNC_BYTES[0] << 16) | (SYNC_BYTES[1] << 8) | SYNC_BYTES[2];
static constexpr uint32_t SYNC_SEQUENCE_MASK = 0xffffff;
// A packet arrives in about 20 ms: this long after its last byte, the rest is not coming
static constexpr uint32_t PARTIAL_PACKET_TIMEOUT_MS = 100;

// The packet reader of Secplus2: the bytes the UART has buffered, put together into packets.
// Split out so unit tests can build it against a fake host, as Secplus2Door is. Host is the class
// that derives from this one (CRTP): Secplus2 on the device. The definitions are in
// secplus2_receive_impl.h, compiled once in secplus2.cpp.
template<typename Host> class Secplus2Receive {
 protected:
  optional<Command> read_command_();
  void wait_for_sync_();    // no packet is being read: the next one starts with a whole sync sequence
  void start_rx_packet_();  // the sync sequence just read is the packet's first three bytes

  Host *host_() { return static_cast<Host *>(this); }

  uint32_t rx_msg_start_{0};  // the last bytes read, compared with SYNC_SEQUENCE
  uint32_t rx_last_read_{0};
  WirePacket rx_packet_;
  uint8_t rx_byte_count_{0};  // of the packet being read, 0 while waiting for its sync sequence
};

}  // namespace esphome::ratgdo::secplus2

#endif  // PROTOCOL_SECPLUSV2
