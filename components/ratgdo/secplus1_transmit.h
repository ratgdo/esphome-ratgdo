#pragma once

#ifdef PROTOCOL_SECPLUSV1

#include "esphome/core/optional.h"
#include "secplus1_door.h"

#include <cstdint>

namespace esphome::ratgdo::secplus1 {

// A byte waiting in Secplus1's transmit queue, due at time (millis())
struct TxCommand {
    CommandType request;
    uint32_t time;
};

// Due times compare as signed differences, so the order holds across the millis() rollover
inline bool due_by(uint32_t time, uint32_t now) { return static_cast<int32_t>(now - time) >= 0; }

// The queue's order: the earliest due goes out first
struct FirstToSend {
    bool operator()(const TxCommand l, const TxCommand r) const { return static_cast<int32_t>(l.time - r.time) > 0; }
};

// The transmit queue of Secplus1: the bytes waiting to go out, ordered by due time, and loop()'s
// sending of the earliest due one, with the release each press queues when it goes out.
// Split out so unit tests can build it against a fake host, as Secplus1Door is. Host is the class
// that derives from this one (CRTP): Secplus1 on the device. The state still lives in Host. The
// definitions are in secplus1_transmit_impl.h, compiled once in secplus1.cpp.
template <typename Host>
class Secplus1Transmit {
protected:
    // Queues a byte due now
    void enqueue_transmit(CommandType cmd);
    // Queues a byte due at time; any value, 0 included, is a due time (the clock wraps to 0)
    void enqueue_transmit(CommandType cmd, uint32_t time);
    optional<CommandType> pending_tx();
    optional<CommandType> pop_pending_tx();
    bool do_transmit_if_pending();
    // A cancelled light or door press due at the front leaves the queue without going out, so the send
    // checks see the byte after it, and it does not take that byte's turn: before transmit_if_due()'s
    // and the 0x37 poll's checks, and before an emulation slot sends
    void drop_cancelled_();
    // A press is going out: queue its release(s)
    void enqueue_command_pair(CommandType cmd);
    // What loop() sends: the earliest due byte, more than 200 ms after the last byte sent
    void transmit_if_due();
    void toggle_lock();

    Host* host_() { return static_cast<Host*>(this); }
};

} // namespace esphome::ratgdo::secplus1

#endif // PROTOCOL_SECPLUSV1
