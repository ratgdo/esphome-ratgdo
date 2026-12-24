#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "esphome/core/optional.h"
#include "secplus2_door.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

static const uint8_t PACKET_LENGTH = 19;
using WirePacket = uint8_t[PACKET_LENGTH];

// The packet reader of Secplus2: the bytes the UART has buffered, put together into packets.
// Split out so unit tests can build it against a fake host, as Secplus2Door is. Host is the class
// that derives from this one (CRTP): Secplus2 on the device. The state still lives in Host. The
// definitions are in secplus2_receive_impl.h, compiled once in secplus2.cpp.
template <typename Host>
class Secplus2Receive {
protected:
    optional<Command> read_command_();
    void wait_for_sync_(); // no packet is being read: the next one starts with a whole sync sequence
    void start_rx_packet_(); // the sync sequence just read is the packet's first three bytes

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
