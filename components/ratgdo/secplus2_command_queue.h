#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"
#include "secplus2_command.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The log tag of every Security+ 2.0 file: one copy in flash
extern const char TAG[];

// Why a queued command was removed, by CommandQueue::Removal
PROGMEM_STRING_TABLE(RemovalReasons, "replaced", "toggled back", "cancelled", "waited too long");

// The Security+ 2.0 commands waiting to go out: one door command, which goes first, and the
// others in order. The last command wins: a newer door command takes the door slot, a newer absolute
// light or lock command replaces the queued ones of its type, and two toggles cancel. A full queue
// drops the new command; a door command always has its slot. Secplus2Door sends next().
class CommandQueue {
public:
    // Commands other than the door's: a clear of all paired devices (10) into an idle queue, or a
    // boot sync (7) with room to spare; 60 bytes
    static constexpr uint8_t SIZE = 10;

    enum class Kind : uint8_t {
        QUERY, // asks for a value; asking twice in a row changes nothing
        ABSOLUTE, // a door, light or lock command that names the state it wants
        TOGGLE, // a door, light or lock toggle, relative to the state before it
        OTHER,
    };
    struct Entry {
        CommandType type;
        uint8_t nibble;
        uint8_t byte1;
        uint8_t byte2;
        uint8_t intent_; // a DoorIntent: a TOGGLE that is CLOSING replaces like a CLOSE

        Entry() = default;
        Entry(const Command& cmd, DoorIntent intent)
            : type(cmd.type)
            , nibble(cmd.nibble)
            , byte1(cmd.byte1)
            , byte2(cmd.byte2)
            , intent_(static_cast<uint8_t>(intent))
        {
        }
        DoorIntent intent() const { return static_cast<DoorIntent>(this->intent_); }
        // A TOGGLE sent for a Close
        bool toggle_closes() const { return this->nibble == TOGGLE_NIBBLE && this->intent() == DoorIntent::CLOSING; }
        Command command() const { return Command(this->type, this->nibble, this->byte1, this->byte2); }
        bool is_door() const { return this->type == CommandType::DOOR_ACTION; }
        Kind kind() const;
    };

    // What an operation removed, as a mask: DoorControl's hooks run on it
    static constexpr uint8_t DOOR_REPLACED = 1; // a door command gave way to a newer one
    static constexpr uint8_t DOOR_DROPPED = 2; // a door command was removed without a replacement
    static constexpr uint8_t READ_BACK = 4; // a light or lock command was dropped or toggled back
    // Room for commands other than the door's
    size_t room() const { return SIZE - this->entries_.size(); }

    uint8_t add(const Command& cmd, DoorIntent intent = DoorIntent::UNKNOWN);
    // Removes the door command, as a newer one does
    uint8_t replace_door() { return this->remove_door_(Removal::REPLACED); }
    uint8_t cancel_door() { return this->remove_door_(Removal::CANCELLED); }
    // Drops the door command; a STOP only with stop_too, as a late Stop is still wanted for a while
    uint8_t drop_late_door(bool stop_too)
    {
        return !stop_too && this->door_.nibble == static_cast<uint8_t>(DoorAction::STOP) ? 0 : this->remove_door_(Removal::LATE);
    }
    // Drops the lock commands; READ_BACK if there were any
    uint8_t drop_late_locks() { return this->remove_(Removal::LATE, CommandType::LOCK); }

    bool has_door() const { return this->door_.is_door(); }
    const Entry& door() const { return this->door_; }
    bool empty() const { return !this->has_door() && this->entries_.empty(); }
    // The command to send: the door's first
    const Entry& next() const { return this->has_door() ? this->door_ : this->entries_[0]; }
    void pop_next();
    // Names a command dropped after waiting too long, as the queue names its own
    static void log_late(ENUM_STR_RET name) { log_removed_(name, Removal::LATE); }
    // The commands other than the door's
    size_t size() const { return this->entries_.size(); }
    const Entry& operator[](size_t i) const { return this->entries_[i]; }

protected:
    // In RemovalReasons order
    enum class Removal : uint8_t {
        REPLACED, // by a newer command of its type
        TOGGLED_BACK, // a toggle undid it
        CANCELLED, // a Stop at rest or a Close at CLOSED
        LATE, // waited too long for a busy line
    };
    static_assert(RemovalReasons::COUNT == static_cast<size_t>(Removal::LATE) + 1, "one reason per Removal");
    // Removes the queued commands of this type, or only the one at index `only`
    uint8_t remove_(Removal why, CommandType type, size_t only = SIZE);
    uint8_t remove_door_(Removal why);
    static void log_removed_(ENUM_STR_RET name, Removal why);

    StaticVector<Entry, SIZE> entries_;
    Entry door_ { Command(), DoorIntent::UNKNOWN }; // type UNKNOWN when there is none; after entries_, so no hole
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
