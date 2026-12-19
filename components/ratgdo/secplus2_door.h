#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

ENUM_SPARSE(CommandType, uint16_t,
    (UNKNOWN, 0x000),
    (GET_STATUS, 0x080),
    (STATUS, 0x081),
    (OBST_1, 0x084), // sent when an obstruction happens?
    (OBST_2, 0x085), // sent when an obstruction happens?
    (BATTERY_STATUS, 0x09d),
    (PAIR_3, 0x0a0),
    (PAIR_3_RESP, 0x0a1),

    (LEARN, 0x181),
    (LOCK, 0x18c),
    (DOOR_ACTION, 0x280),
    (LIGHT, 0x281),
    (MOTOR_ON, 0x284),
    (MOTION, 0x285),

    (GET_PAIRED_DEVICES, 0x307), // nibble 0 for total, 1 wireless, 2 keypads, 3 wall, 4 accessories.
    (PAIRED_DEVICES, 0x308), // byte2 holds number of paired devices
    (CLEAR_PAIRED_DEVICES, 0x30D), // nibble 0 to clear remotes, 1 keypads, 2 wall, 3 accessories (offset from above)

    (LEARN_1, 0x391),
    (PING, 0x392),
    (PING_RESP, 0x393),

    (PAIR_2, 0x400),
    (PAIR_2_RESP, 0x401),
    (SET_TTC, 0x402), // ttc_in_seconds = (byte1<<8)+byte2
    (CANCEL_TTC, 0x408), // ?
    (TTC, 0x40a), // Time to close
    (GET_OPENINGS, 0x48b),
    (OPENINGS, 0x48c), // openings = (byte1<<8)+byte2
)

inline bool operator==(const uint16_t cmd_i, const CommandType& cmd_e) { return cmd_i == static_cast<uint16_t>(cmd_e); }
inline bool operator==(const CommandType& cmd_e, const uint16_t cmd_i) { return cmd_i == static_cast<uint16_t>(cmd_e); }

struct Command {
    CommandType type;
    uint8_t nibble;
    uint8_t byte1;
    uint8_t byte2;

    Command()
        : type(CommandType::UNKNOWN)
    {
    }
    Command(CommandType type_, uint8_t nibble_ = 0, uint8_t byte1_ = 0, uint8_t byte2_ = 0)
        : type(type_)
        , nibble(nibble_)
        , byte1(byte1_)
        , byte2(byte2_)
    {
    }
};

// The door commands, outgoing command queue and status decoding of Secplus2, split out so unit
// tests can build them against a fake host instead of ESPHome, as DoorControl is for
// RATGDOComponent. Host is the class that derives from this one (CRTP): Secplus2 on the device. The
// definitions are in secplus2_door_impl.h, compiled once in secplus2.cpp.
//
// Commands wait in a fixed-size queue and go out one at a time, at least TX_MIN_GAP_MS apart. A
// packet is encoded with the rolling code when it is transmitted, so codes go out in send order.
// A door press is followed by its release RELEASE_DELAY_MS after the press went out, with the
// press's code; nothing else is sent in between, and a press already sent is never cancelled.
// Door commands go ahead of the other kinds; the rest go out in the order sent.
//
// A newer absolute door, light or lock command (not a toggle) replaces the queued ones of its type;
// a toggle cancels a queued toggle of its type, and queues behind an absolute one. A query is not
// queued again while an identical one waits at the tail. A door, light or lock command that waits
// longer than MAX_ACTION_WAIT_MS on a busy line is dropped. Queued commands carry no callbacks:
// the only thing that waits on a packet is a press's release, scheduled once the press goes out.
template <typename Host>
class Secplus2Door {
public:
    void door_action(DoorAction action);
    // Drops the door commands not yet sent; true if there were any. DoorControl's Stop calls it
    // first, so a Stop always calls off a queued move, even with the door still at rest.
    bool cancel_queued_door_commands();

    // A sync query, a door, a light and a lock command, and one spare: a newer door, light or lock
    // command replaces the queued one, and sync asks for one missing value per pass
    static constexpr uint8_t COMMAND_QUEUE_SIZE = 5;
    // From the end of one packet to the start of the next. The press to release and learn steps
    // were already 150 ms apart; the ratgdo firmware spaces its whole send queue the same
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    static constexpr uint32_t RELEASE_DELAY_MS = 150;
    // As long as a packet waits on a busy line before Secplus2 warns the opener is not connected
    static constexpr uint16_t MAX_ACTION_WAIT_MS = 5000;

protected:
    void door_command(DoorAction action);
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // One sync pass: queries the first value still unknown (door state, openings, then the paired
    // device counts) and returns its place in that order, or SYNC_DONE once all are known
    uint8_t query_first_unsynced();
    static constexpr uint8_t SYNC_DONE = 7;

    void queue_command(const Command& cmd);
    // Sends the next packet if the gap since the last one has passed. False when it waits on a
    // busy line.
    bool transmit_queued();
    // A packet is waiting to go out, now or once a release is due
    bool has_queued_packet() const { return !this->queue_.empty() || this->release_ == ReleaseState::DUE; }

    Host* host_() { return static_cast<Host*>(this); }

    struct QueuedCommand {
        Command cmd;
        uint16_t queued_ms; // low 16 bits of millis() when queued
    };
    // Keeps the queued entries keep(entry, index) returns true for, in order
    template <typename Keep>
    void filter_queue_(Keep&& keep);
    void queue_door_command_(const QueuedCommand& entry);
    void drop_stale_();

    enum class ReleaseState : uint8_t {
        NONE,
        WAITING, // a press went out; its release is not due yet and holds the queue
        DUE, // the release goes out next
    };

    uint32_t last_tx_ms_ { 0 };
    uint32_t release_code_ { 0 }; // the rolling code the press went out with
    StaticRingBuffer<QueuedCommand, COMMAND_QUEUE_SIZE> queue_;
    ReleaseState release_ { ReleaseState::NONE };
    uint8_t release_nibble_ { 0 };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
