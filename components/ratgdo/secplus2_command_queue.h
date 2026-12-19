#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"
#include "secplus2_command.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// Why a queued command was removed, by CommandQueue::Removal
PROGMEM_STRING_TABLE(RemovalReasons, "replaced", "toggled back", "cancelled", "queue full", "waited too long");

// The Security+ 2.0 commands waiting to go out, and the rules for what replaces, cancels or makes
// room for what. It knows nothing of the opener or the line: Secplus2Door sends the front entry
// and acts on the Change each operation returns.
//
// Door commands go ahead of the other kinds; the rest keep their order. A newer absolute door,
// light or lock command replaces the queued ones of its type; a toggle cancels a queued toggle of
// its type and queues behind an absolute one. A query is not queued again while an identical one
// waits among the queries at the tail.
class CommandQueue {
public:
    // At worst a clear of all paired devices (10 commands) with a door and a light command; 8 bytes
    // an entry, 96 bytes in all
    static constexpr uint8_t SIZE = 12;
    // A door, light or lock command that waited this long is dropped rather than sent late
    static constexpr uint16_t MAX_WAIT_MS = 5000;

    enum class Kind : uint8_t {
        QUERY, // asks for a value; asking twice in a row changes nothing
        ABSOLUTE, // a door, light or lock command that names the state it wants
        TOGGLE, // a door, light or lock toggle, relative to the state before it
        OTHER,
    };
    // A Command's fields with the queue's own in 8 bytes; a Command alone pads to 6
    struct Entry {
        CommandType type;
        uint8_t nibble;
        uint8_t byte1;
        uint8_t byte2;
        uint8_t toggle_closes : 1; // a TOGGLE sent for a Close: replaces like a CLOSE
        uint8_t marked : 1; // chosen for remove_marked_()
        uint16_t queued_ms; // short_ms() when queued

        Entry() = default;
        Entry(const Command& cmd, uint16_t queued_at, bool closes)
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
        bool is_light_or_lock() const { return this->type == CommandType::LIGHT || this->type == CommandType::LOCK; }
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
    static_assert(sizeof(Entry) == 8, "SIZE's RAM cost assumes 8 bytes an entry");

    // What an operation removed, for the caller to act on
    struct Change {
        bool door_replaced : 1; // a door command gave way to a newer one
        bool door_dropped : 1; // a door command was removed without a replacement
        bool read_status : 1; // a light or lock command was removed: its state needs reading back
        Change& operator|=(const Change& other)
        {
            this->door_replaced |= other.door_replaced;
            this->door_dropped |= other.door_dropped;
            this->read_status |= other.read_status;
            return *this;
        }
    };

    Change add(const Command& cmd, uint16_t now, bool toggle_closes = false);
    // Removes every queued command of cmd's type, as a newer absolute one does
    Change replace(const Command& cmd);
    Change cancel_doors();
    // Drops the door, light and lock commands older than MAX_WAIT_MS
    Change drop_stale(uint16_t now);
    // Drops the TOGGLEs sent for a Close, once the door reads CLOSED
    Change drop_toggle_closes();
    // Whether `needed` more commands fit; if not, warns that `what` is not started
    bool has_room(uint8_t needed, const LogString* what) const;

    bool empty() const { return this->entries_.empty(); }
    bool full() const { return this->entries_.size() == SIZE; }
    size_t size() const { return this->entries_.size(); }
    const Entry& front() const { return this->entries_[0]; }
    const Entry& operator[](size_t i) const { return this->entries_[i]; }
    void pop_front();

protected:
    // In RemovalReasons order
    enum class Removal : uint8_t {
        REPLACED, // by a newer absolute command of its type
        TOGGLED_BACK, // a toggle undid it
        CANCELLED, // a Stop at rest, a Close at CLOSED, or a door that closed first
        QUEUE_FULL, // to make room for a door command, or the new command itself
        WAITED_TOO_LONG,
    };
    static_assert(RemovalReasons::COUNT == static_cast<size_t>(Removal::WAITED_TOO_LONG) + 1, "one reason per Removal");
    // The user's own doing logs at debug level; a command lost to a full queue or a long wait warns
    static bool is_drop_(Removal why) { return why == Removal::QUEUE_FULL || why == Removal::WAITED_TOO_LONG; }
    static void log_removed_(Removal why, CommandType type);
    // Removes the marked entries, and the toggles behind a removed absolute command of their type
    Change remove_marked_(Removal why);
    Change replace_type_(CommandType type);
    // Removes what a door command entering a full queue may displace; false if only door
    // commands are queued
    bool make_room_for_door_(Change& change);

    StaticVector<Entry, SIZE> entries_;
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
