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
    // A door command other than STOP, or a lock command, not sent by then is dropped; the light and
    // queries wait as long as needed
    static constexpr uint16_t DOOR_MAX_WAIT_MS = 5000;
    // A STOP waits longer, but not for a line busy for minutes: it could stop a door started since
    static constexpr uint16_t STOP_MAX_WAIT_MS = 30000;

    // The command's tail padding holds the flag, so with the stamp an entry is 8 bytes
    struct Entry : Command {
        bool closes : 1; // a TOGGLE sent for a Close: it replaces like a CLOSE
        bool held : 1; // a STOP held past DOOR_MAX_WAIT_MS: what waited behind it was dropped
        uint16_t queued_ms; // the loop time it was queued at, its low 16 bits: ages up to a minute

        Entry() = default;
        Entry(const Command& cmd, bool closes, uint16_t now)
            : Command(cmd)
            , closes(closes)
            , held(false)
            , queued_ms(now)
        {
        }
        bool is_door() const { return this->type == CommandType::DOOR_ACTION; }
        Kind kind() const;
    };

    // What an operation removed, as a mask: DoorControl's hook runs on it
    static constexpr uint8_t DOOR_REMOVED = 1; // a door command was removed, or a STOP held too long
    static constexpr uint8_t READ_BACK = 2; // a light or lock command was dropped or toggled back
    // Room for commands other than the door's
    size_t room() const { return SIZE - this->entries_.size(); }

    // now: the loop time, which stamps the entry
    uint8_t add(const Command& cmd, bool closes, uint16_t now);
    // Removes the door command, as a newer one does
    uint8_t replace_door() { return this->remove_door_(Removal::REPLACED); }
    uint8_t cancel_door() { return this->remove_door_(Removal::CANCELLED); }
    // Drops next() if it waited longer than its type may: a door command or a lock
    // DOOR_MAX_WAIT_MS, a STOP STOP_MAX_WAIT_MS. READ_BACK for a lock. A STOP past DOOR_MAX_WAIT_MS
    // is kept, with DOOR_REMOVED once: what waits behind it is not wanted that late
    uint8_t drop_late(uint16_t now);

    bool has_door() const { return this->door_.is_door(); }
    const Entry& door() const { return this->door_; }
    bool empty() const { return !this->has_door() && this->entries_.empty(); }
    // The command to send: the door's first
    const Entry& next() const { return this->has_door() ? this->door_ : this->entries_[0]; }
    void pop_next();
    // The commands other than the door's
    size_t size() const { return this->entries_.size(); }
    const Entry& operator[](size_t i) const { return this->entries_[i]; }

    // In RemovalReasons order
    enum class Removal : uint8_t {
        REPLACED, // by a newer command of its type
        TOGGLED_BACK, // a toggle undid it
        CANCELLED, // a Stop at rest or a Close at CLOSED
        LATE, // waited too long for a busy line
    };
    static_assert(RemovalReasons::COUNT == static_cast<size_t>(Removal::LATE) + 1, "one reason per Removal");
    // DoorControl names what waited behind a STOP held too long with it
    static void log_removed(ENUM_STR_RET name, Removal why);

protected:
    // Removes the queued commands of this type, or only the one at index `only`
    uint8_t remove_(Removal why, CommandType type, size_t only = SIZE);
    uint8_t remove_door_(Removal why);

    StaticVector<Entry, SIZE> entries_;
    Entry door_ { Command(), false, 0 }; // type UNKNOWN when there is none; after entries_, so no hole
};
static_assert(sizeof(CommandQueue::Entry) == 8, "a command, its flag in the padding, and a 16-bit stamp");

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
