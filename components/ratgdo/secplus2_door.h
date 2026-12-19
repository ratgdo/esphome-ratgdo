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
    bool operator==(const Command& other) const
    {
        return this->type == other.type && this->nibble == other.nibble && this->byte1 == other.byte1 && this->byte2 == other.byte2;
    }
};

// The door commands, outgoing command queue, sync queries and status decoding of Secplus2, split
// out so unit tests can build them against a fake host instead of ESPHome, as DoorControl is for
// RATGDOComponent. Host is the class that derives from this one (CRTP): Secplus2 on the device. The
// definitions are in secplus2_door_impl.h, compiled once in secplus2.cpp.
//
// Every command goes in through queue_command() and out one packet at a time, at least
// TX_MIN_GAP_MS apart. A packet is encoded with the rolling code when it is transmitted, so codes
// go out in send order. A door press is followed by its release one gap later, with the press's
// code; nothing else is sent in between, and a press already sent is never cancelled. Door
// commands go ahead of the other kinds; the rest go out in the order queued.
//
// A newer absolute door, light or lock command (not a toggle) replaces the queued ones of its type;
// a toggle cancels a queued toggle of its type, and queues behind an absolute one. A query is not
// queued again while an identical one waits at the tail. A door, light or lock command that waits
// longer than MAX_ACTION_WAIT_MS on a busy line is dropped. Queued commands carry no callbacks.
template <typename Host>
class Secplus2Door {
public:
    void door_action(DoorAction action);
    // Drops the door commands not yet sent; true if there were any. DoorControl's Stop at rest
    // calls it, so a Stop always calls off a move that has not gone out yet.
    bool cancel_queued_door_commands();

    // The worst case, everything at once: a sync's 7 queries, a clear of all paired devices (4
    // clears, a status and 5 paired device queries), a learn pair and its status, and a door, a
    // light and a lock command: 22. Each entry is 8 bytes, so 192 bytes of RAM
    static constexpr uint8_t COMMAND_QUEUE_SIZE = 24;
    // From one packet to the next, and from a press to its release. The press to release and learn
    // steps were already 150 ms apart; the ratgdo firmware spaces its whole send queue the same
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // How long a door, light or lock command may wait on a busy line, and when to warn about it
    static constexpr uint16_t MAX_ACTION_WAIT_MS = 5000;
    // Added to the rolling code once per sync() when the opener does not answer, in case a crash
    // lost the last saved code. A guess: the code is saved at most once a minute
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

protected:
    void door_command(DoorAction action);
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // The only way a command goes out
    void queue_command(const Command& cmd);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);

    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    void clear_paired_devices(PairedDevice kind);
    void activate_learn();
    void inactivate_learn();

    // One sync pass: queues a query for every value still unknown (door state, openings, then the
    // paired device counts ALL to ACCESSORY); false once all are known. A pass that finds nothing
    // answered since the previous one bumps the rolling code, once per sync.
    bool sync_pass();
    void sync_reset()
    {
        this->sync_missing_ = SYNC_FIRST_PASS;
        this->sync_bumped_ = false;
    }
    static constexpr uint8_t SYNC_FIRST_PASS = 0xFF; // no pass yet: a bit for each value, and more

    // Sends the next packet once the gap since the last one has passed. False when it waits on a
    // busy line.
    bool transmit_queued();
    // A packet is waiting to go out: the queue, or a release
    bool has_queued_packet() const { return !this->queue_.empty() || this->release_pending_; }

    Host* host_() { return static_cast<Host*>(this); }

    struct QueuedCommand {
        Command cmd;
        uint16_t queued_ms; // low 16 bits of millis() when queued
    };
    enum class Kind : uint8_t {
        QUERY, // asks for a value; asking twice in a row changes nothing
        ABSOLUTE, // a door, light or lock command that names the state it wants
        TOGGLE, // a door, light or lock toggle, relative to the state before it
        OTHER,
    };
    static Kind kind_(const Command& cmd);
    // A bit for each value sync() still waits for, in sync_pass()'s order
    uint8_t sync_missing_values_();
    // Removes the queued entries pred(entry) is true for, keeping the order
    template <typename Pred>
    void erase_if_(Pred&& pred);
    void drop_stale_();
    void line_busy_();
    void line_free_();

    uint32_t last_tx_ms_ { 0 };
    uint32_t release_code_ { 0 }; // the rolling code the press went out with
    uint32_t busy_since_ms_ { 0 }; // first failed attempt on a busy line, 0 while it is free
    StaticVector<QueuedCommand, COMMAND_QUEUE_SIZE> queue_;
    uint8_t release_nibble_ { 0 };
    uint8_t sync_missing_ { SYNC_FIRST_PASS }; // what the last sync pass found unknown
    bool release_pending_ { false };
    bool busy_warned_ { false };
    bool sync_bumped_ { false };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
