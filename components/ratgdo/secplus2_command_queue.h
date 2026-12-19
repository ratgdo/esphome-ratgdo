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

// The Security+ 2.0 commands waiting to go out. Door commands go first, and the last command wins:
// a newer absolute command replaces the queued ones of its type, and two toggles cancel. A full
// queue drops the new command. Secplus2Door sends the front entry.
class CommandQueue {
public:
    // A clear of all paired devices (10) with a door, a light and a lock command, or a boot sync (7)
    // and more; 96 bytes
    static constexpr uint8_t SIZE = 16;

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
    static_assert(sizeof(Entry) == 6, "SIZE's RAM cost assumes 6 bytes an entry");

    // What an operation removed, as a mask: DoorControl's hooks run on it
    static constexpr uint8_t DOOR_REPLACED = 1; // a door command gave way to a newer one
    static constexpr uint8_t DOOR_DROPPED = 2; // a door command was removed without a replacement
    static constexpr uint8_t READ_BACK = 4; // a light or lock command was dropped or toggled back
    // Room for other commands: the last slot is kept for a door command, the one before it for
    // the GET_STATUS reading back a light or lock that did not fit
    size_t room() const { return SIZE - 2 > this->entries_.size() ? SIZE - 2 - this->entries_.size() : 0; }

    uint8_t add(const Command& cmd, DoorIntent intent = DoorIntent::UNKNOWN, bool read_back = false);
    // Removes every queued command of this type, as a newer absolute one does
    uint8_t replace(CommandType type) { return this->remove_(Removal::REPLACED, type); }
    uint8_t cancel_doors() { return this->remove_(Removal::CANCELLED, CommandType::DOOR_ACTION); }
    // Drops the door commands other than STOP: a late Stop is still wanted
    uint8_t drop_late_doors() { return this->remove_(Removal::LATE, CommandType::DOOR_ACTION); }
    // Drops the lock commands; READ_BACK if there were any
    uint8_t drop_late_locks() { return this->remove_(Removal::LATE, CommandType::LOCK); }

    bool empty() const { return this->entries_.empty(); }
    size_t size() const { return this->entries_.size(); }
    const Entry& front() const { return this->entries_[0]; }
    const Entry& operator[](size_t i) const { return this->entries_[i]; }
    void pop_front();

protected:
    // In RemovalReasons order
    enum class Removal : uint8_t {
        REPLACED, // by a newer absolute command of its type
        TOGGLED_BACK, // a toggle undid it
        CANCELLED, // a Stop at rest or a Close at CLOSED
        LATE, // waited too long for a busy line; a STOP stays
    };
    static_assert(RemovalReasons::COUNT == static_cast<size_t>(Removal::LATE) + 1, "one reason per Removal");
    // Removes the queued commands of this type, or only the one at index `only`
    uint8_t remove_(Removal why, CommandType type, size_t only = SIZE);

    StaticVector<Entry, SIZE> entries_;
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
