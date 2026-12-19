#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "esphome/core/progmem.h"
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

// The nibble of a door, light or lock command that toggles instead of naming a state
static constexpr uint8_t TOGGLE_NIBBLE = static_cast<uint8_t>(DoorAction::TOGGLE);
static_assert(static_cast<uint8_t>(LightAction::TOGGLE) == TOGGLE_NIBBLE && static_cast<uint8_t>(LockAction::TOGGLE) == TOGGLE_NIBBLE,
    "door, light and lock commands share the toggle nibble");

// A door command is a button press then its release: byte1 says which, byte2 is always 1
static constexpr uint8_t DOOR_BUTTON_PRESSED = 1;
static constexpr uint8_t DOOR_BUTTON_RELEASED = 0;
static constexpr uint8_t DOOR_ACTION_BYTE2 = 1;
inline Command door_press(DoorAction action)
{
    return Command(CommandType::DOOR_ACTION, static_cast<uint8_t>(action), DOOR_BUTTON_PRESSED, DOOR_ACTION_BYTE2);
}
inline Command door_release(uint8_t action_nibble)
{
    return Command(CommandType::DOOR_ACTION, action_nibble, DOOR_BUTTON_RELEASED, DOOR_ACTION_BYTE2);
}
inline bool is_door_press(const Command& cmd) { return cmd.type == CommandType::DOOR_ACTION && cmd.byte1 == DOOR_BUTTON_PRESSED; }

// CLEAR_PAIRED_DEVICES numbers the kinds from 0 for remotes: one below PairedDevice, where 0 is ALL
inline Command clear_paired_command(PairedDevice kind)
{
    return Command(CommandType::CLEAR_PAIRED_DEVICES, static_cast<uint8_t>(kind) - static_cast<uint8_t>(PairedDevice::REMOTE));
}

// LEARN nibbles, as the wall control's learn button sends them
static constexpr uint8_t LEARN_NIBBLE_IDLE = 0;
static constexpr uint8_t LEARN_NIBBLE_ACTIVATE = 1;

// A queued command keeps the low 16 bits of millis() to stay small; that times a wait of a few
// seconds, which is all it is used for
inline uint16_t short_ms(uint32_t ms) { return static_cast<uint16_t>(ms); }
inline uint16_t short_ms_since(uint16_t then, uint16_t now)
{
    const int16_t elapsed = static_cast<int16_t>(now - then);
    return elapsed < 0 ? 0 : elapsed; // then read after now: none has passed
}
// Milliseconds from then to now, 0 when then was read after now
inline uint32_t ms_since(uint32_t then, uint32_t now)
{
    const int32_t elapsed = static_cast<int32_t>(now - then);
    return elapsed < 0 ? 0 : elapsed;
}

// Why a queued command was removed, by Secplus2Door::Removal
PROGMEM_STRING_TABLE(RemovalReasons, "replaced", "toggled back", "cancelled", "queue full", "waited too long");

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
// longer than MAX_ACTION_WAIT_MS is dropped. Queued commands carry no callbacks.
template <typename Host>
class Secplus2Door {
public:
    // toggle_closes: a TOGGLE sent for a Close, on openers that ignore CLOSE. It replaces queued
    // door commands as a CLOSE would, rather than cancelling a queued toggle
    void door_action(DoorAction action, bool toggle_closes = false);
    // Drops the door commands not yet sent; true if there were any. DoorControl's Stop at rest
    // calls it, so a Stop always calls off a move that has not gone out yet.
    bool cancel_queued_door_commands();
    // Which way a door press sent and not yet answered by a STATUS moves the door: OPENING or
    // CLOSING, else UNKNOWN. DoorControl goes by it until the door reports moving
    DoorState door_press_in_flight() const;

    // Sized for the largest realistic burst: a clear of all paired devices (4 clears, a status
    // and 5 paired device queries) with a door and a light command, or a boot sync's 7 queries
    // with a door, a light and a lock command. Beyond that, eviction makes room for a door
    // command and anything else is logged and dropped. 8 bytes an entry, so 96 bytes of RAM
    static constexpr uint8_t COMMAND_QUEUE_SIZE = 12;
    // From one packet to the next, and from a press to its release. The press to release and learn
    // steps were already 150 ms apart; the ratgdo firmware spaces its whole send queue the same
    static constexpr uint32_t TX_MIN_GAP_MS = 150;
    // After a door press goes out, how long the same press counts as a repeat while the door has
    // not reported a state since. The opener reports within a few hundred ms; DoorControl's own
    // retries come later than this
    static constexpr uint32_t DOOR_REPORT_WAIT_MS = 1000;
    // How long a door, light or lock command may wait to go out, and when to warn about a busy line
    static constexpr uint16_t MAX_ACTION_WAIT_MS = 5000;
    // The rolling code counter is saved to flash only now and then (at most once per preferences
    // flash_write_interval, 1min in base.yaml), so after a crash it can be behind codes the opener
    // already accepted, and the opener then ignores us. A sync the opener leaves unanswered jumps
    // the counter ahead by this much once (see sync_pass()); 60 covers any realistic burst of
    // commands between two saves
    static constexpr uint8_t MAX_CODES_WITHOUT_FLASH_WRITE = 60;

    // Secplus2::sync() calls this before its first sync_pass()
    void sync_started() { this->queue_flags_.sync_retry = this->queue_flags_.sync_code_jumped = false; }
    // An OPENINGS or PAIRED_DEVICES reply; a STATUS counts too (status_received())
    void sync_reply_received() { this->queue_flags_.sync_answered = true; }

protected:
    // The door, light, lock, obstruction and learn states in a STATUS packet
    void status_received(const Command& cmd);

    // The only way a command goes out: it is queued, and loop() sends it
    void queue_command(const Command& cmd, bool toggle_closes = false);
    void query_status() { this->queue_command(CommandType::GET_STATUS); }
    void query_openings() { this->queue_command(CommandType::GET_OPENINGS); }
    void query_paired_devices(PairedDevice kind);
    // All kinds, ALL to ACCESSORY
    void query_paired_devices();
    // The commands each sequence queues: the clears or learn presses, then the read-backs
    static constexpr uint8_t CLEAR_ONE_KIND_COMMANDS = 3; // the clear, a status and its count
    static constexpr uint8_t CLEAR_ALL_COMMANDS = 10; // four clears, a status and five counts
    static constexpr uint8_t LEARN_COMMANDS = 3; // two learn packets and a status
    void clear_paired_devices(PairedDevice kind);
    void activate_learn();
    void inactivate_learn();

    // One sync pass: queues a query for every value still unknown (door state, openings, then the
    // paired device counts ALL to ACCESSORY); false once all are known. A retry with no answer
    // since the last pass moves the rolling code on first, once per sync.
    bool sync_pass();
    // Asks for a paired device count the opener has not reported yet; true if it is known
    bool sync_paired_(uint8_t count, PairedDevice kind);

    // Sends the next packet once the gap since the last one has passed. False when it sent one or
    // found the line busy: either way the loop pass has done its blocking work and leaves reading
    // to the next. now is millis(), read once by the caller
    bool transmit_queued(uint32_t now);
    // A packet is waiting to go out: the queue, or a release
    bool has_queued_packet() const { return !this->queue_.empty() || this->press_.release_pending; }

    Host* host_() { return static_cast<Host*>(this); }

    enum class Kind : uint8_t {
        QUERY, // asks for a value; asking twice in a row changes nothing
        ABSOLUTE, // a door, light or lock command that names the state it wants
        TOGGLE, // a door, light or lock toggle, relative to the state before it
        OTHER,
    };
    // A Command's fields with the queue's own, laid out to fill 8 bytes: a Command alone pads to
    // 6, so holding one would make an entry 10
    struct QueuedCommand {
        CommandType type;
        uint8_t nibble;
        uint8_t byte1;
        uint8_t byte2;
        uint8_t toggle_closes : 1; // see door_action()
        uint8_t marked : 1; // chosen for remove_marked_()
        uint16_t queued_ms; // short_ms() when queued

        QueuedCommand() = default;
        QueuedCommand(const Command& cmd, uint16_t queued_at, bool closes)
            : type(cmd.type)
            , nibble(cmd.nibble)
            , byte1(cmd.byte1)
            , byte2(cmd.byte2)
            , toggle_closes(closes)
            , marked(false)
            , queued_ms(queued_at)
        {
        }
        Command command() const { return Command(this->type, this->nibble, this->byte1, this->byte2); }
        bool is_door() const { return this->type == CommandType::DOOR_ACTION; }

        Kind kind() const
        {
            switch (this->type) {
            case CommandType::GET_STATUS:
            case CommandType::GET_OPENINGS:
            case CommandType::GET_PAIRED_DEVICES:
                return Kind::QUERY;
            case CommandType::DOOR_ACTION:
            case CommandType::LIGHT:
            case CommandType::LOCK:
                return this->nibble == TOGGLE_NIBBLE && !this->toggle_closes ? Kind::TOGGLE : Kind::ABSOLUTE;
            default:
                return Kind::OTHER;
            }
        }
    };
    static_assert(sizeof(QueuedCommand) == 8, "a queue entry is 8 bytes; COMMAND_QUEUE_SIZE's RAM cost assumes it");
    // Why queued commands are removed before they go out, in RemovalReasons order
    enum class Removal : uint8_t {
        REPLACED, // by a newer absolute command of its type
        TOGGLED_BACK, // a toggle undid it
        CANCELLED, // a Stop at rest, or a Close at CLOSED
        QUEUE_FULL, // to make room for a door command, or the new command itself
        WAITED_TOO_LONG,
    };
    static_assert(RemovalReasons::COUNT == static_cast<size_t>(Removal::WAITED_TOO_LONG) + 1, "one reason per Removal");
    // The user's own doing logs at debug level; a command lost to a full queue or a long wait warns
    static bool is_drop_(Removal why) { return why == Removal::QUEUE_FULL || why == Removal::WAITED_TOO_LONG; }
    // Every queued command leaves early through here: the marked ones go, and so do the toggles
    // behind a removed absolute command of their type. DoorControl hears of a removed door
    // command. True if a light or lock command was removed
    bool remove_marked_(Removal why);
    static void log_removed_(Removal why, CommandType type);
    // Whether a sequence of `needed` commands fits in the queue whole; if not, warns that `what`
    // is not started. A sequence cut off partway would leave learn on or the opener half cleared
    bool has_room_(uint8_t needed, const LogString* what);
    void add_(const QueuedCommand& added);
    void replace_queued_(const QueuedCommand& added);
    bool repeats_sent_press_(const Command& cmd, bool toggle_closes, uint32_t now) const;
    void refresh_status_(uint16_t queued_ms);
    // Removes what a door command entering a full queue may displace; false if only door commands
    // are queued
    bool make_room_for_door_();
    void drop_stale_(uint32_t now);
    void line_busy_(uint32_t now);
    void line_free_();

    // The last door press sent: its release goes out next with its code, and the same press is a
    // repeat until a STATUS shows its result
    struct SentPress {
        uint32_t code;
        uint32_t ms;
        uint8_t nibble;
        DoorState door_state; // when it went out
        bool toggle_closes : 1;
        bool release_pending : 1;
        bool unanswered : 1;
    };
    // Whether the last attempt found the line busy, since when, and whether that was warned about
    struct Line {
        uint32_t busy_since_ms;
        bool busy_now : 1;
        bool warned : 1;
    };
    struct Flags {
        bool status_refresh_pending : 1; // a light or lock command was dropped from a full queue
        bool sync_retry : 1; // a pass of this sync already ran
        bool sync_answered : 1; // the opener replied since the last sync pass
        bool sync_code_jumped : 1; // this sync moved the rolling code on
    };

    uint32_t last_tx_ms_ { 0 };
    SentPress press_ { };
    Line line_ { };
    StaticVector<QueuedCommand, COMMAND_QUEUE_SIZE> queue_;
    Flags queue_flags_ { };
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
