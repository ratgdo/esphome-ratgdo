#pragma once

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/log.h"
#include "secplus2_command.h"

#include <cstdint>

namespace esphome::ratgdo::secplus2 {

// The Security+ 2.0 commands waiting to go out: one door command, which goes first, and the
// others in order. The last command wins: a newer door command takes the door slot, and a newer
// absolute light or lock command replaces the queued ones of its type. A full queue drops the new
// command; a door command always has its slot. Secplus2Door sends next().
class CommandQueue {
public:
    // Commands other than the door's: a clear of all paired devices (10) into an idle queue, or a
    // boot sync (7) with room to spare; 60 bytes
    static constexpr uint8_t SIZE = 10;

    enum class Kind : uint8_t {
        QUERY, // asks for a value; asking twice in a row changes nothing
        ABSOLUTE, // a door, light or lock command that names the state it wants
        OTHER, // a toggle among them, which a newer command does not undo
    };
    static Kind kind_of(const Command& cmd);

    // Room for commands other than the door's
    size_t room() const { return SIZE - this->count_; }

    // Each operation below returns the door command it removed, UNKNOWN for none: DoorControl's
    // hook runs on it
    DoorAction add(const Command& cmd);
    // Removes the door command, with a log line
    DoorAction cancel_door();
    // Drops every command, the door's included
    DoorAction clear()
    {
        this->count_ = 0;
        return this->drop_door_();
    }

    bool has_door() const { return this->door_.type() == CommandType::DOOR_ACTION; }
    const Command& door() const { return this->door_; }
    bool empty() const { return !this->has_door() && this->count_ == 0; }
    // The command to send: the door's first
    const Command& next() const { return this->has_door() ? this->door_ : this->entries_[0]; }
    void pop_next();
    // The commands other than the door's
    size_t size() const { return this->count_; }
    const Command& operator[](size_t i) const { return this->entries_[i]; }

protected:
    // Removes the queued commands of this type
    void remove_(CommandType type);
    void erase_at_(uint8_t i);
    DoorAction drop_door_()
    {
        if (!this->has_door()) {
            return DoorAction::UNKNOWN;
        }
        const auto removed = static_cast<DoorAction>(this->door_.nibble());
        this->door_ = Command();
        return removed;
    }

    Command entries_[SIZE];
    Command door_ { }; // type UNKNOWN when there is none
    uint8_t count_ { 0 }; // of entries_
};

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
