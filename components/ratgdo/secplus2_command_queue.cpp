#include "esphome/core/defines.h"

#ifdef PROTOCOL_SECPLUSV2

#include "secplus2_command_queue.h"

#include <algorithm>

namespace esphome::ratgdo::secplus2 {

#ifdef USE_ESP8266
const char TAG[] PROGMEM = "ratgdo_secplus2";
#else
const char TAG[] = "ratgdo_secplus2";
#endif

CommandQueue::Kind CommandQueue::Entry::kind() const
{
    switch (this->type) {
    case CommandType::GET_STATUS:
    case CommandType::GET_OPENINGS:
    case CommandType::GET_PAIRED_DEVICES:
        return Kind::QUERY;
    case CommandType::DOOR_ACTION:
    case CommandType::LIGHT:
    case CommandType::LOCK:
        return this->nibble == TOGGLE_NIBBLE && this->intent() == DoorIntent::UNKNOWN ? Kind::TOGGLE : Kind::ABSOLUTE;
    default:
        return Kind::OTHER;
    }
}

uint8_t CommandQueue::remove_marked_(Removal why)
{
    bool door_removed = false;
    size_t kept = 0;
    for (size_t i = 0; i < this->entries_.size(); i++) {
        const Entry q = this->entries_[i];
        if (!q.marked) {
            this->entries_[kept++] = q;
            continue;
        }
        ESP_LOGD(TAG, "Removing queued %s: %s", LOG_STR_ARG(CommandType_to_string(q.type)),
            LOG_STR_ARG(RemovalReasons::get_log_str(why)));
        door_removed |= q.is_door();
    }
    this->entries_.resize(kept);
    if (!door_removed) {
        return 0;
    }
    return why == Removal::REPLACED ? DOOR_REPLACED : DOOR_DROPPED;
}

uint8_t CommandQueue::replace(CommandType type)
{
    bool any = false;
    for (auto& q : this->entries_) {
        q.marked = q.type == type;
        any |= q.marked;
    }
    return any ? this->remove_marked_(Removal::REPLACED) : 0;
}

uint8_t CommandQueue::add(const Command& cmd, DoorIntent intent, bool read_back)
{
    const Entry added(cmd, intent);
    const Kind kind = added.kind();
    uint8_t change = 0;
    if (kind == Kind::QUERY) {
        // Only among the queries at the tail: one behind another command reads what it changed
        for (size_t i = this->entries_.size(); i > 0 && this->entries_[i - 1].kind() == Kind::QUERY; i--) {
            const Entry& q = this->entries_[i - 1];
            if (q.type == added.type && q.nibble == added.nibble && q.byte1 == added.byte1 && q.byte2 == added.byte2) {
                return 0;
            }
        }
    } else if (kind == Kind::TOGGLE) {
        // Two toggles cancel; behind an absolute command a toggle stays
        for (size_t i = this->entries_.size(); i > 0; i--) {
            Entry& q = this->entries_[i - 1];
            if (q.type != added.type) {
                continue;
            }
            if (q.kind() != Kind::TOGGLE) {
                break;
            }
            for (auto& e : this->entries_) {
                e.marked = false;
            }
            q.marked = true;
            // A STATUS between the two can have shown the first one's state: read it again
            return this->remove_marked_(Removal::TOGGLED_BACK) | (added.is_door() ? 0 : READ_BACK);
        }
    } else if (kind == Kind::ABSOLUTE) {
        change = this->replace(added.type);
    }

    // The last slot is kept for a door command: a Stop always fits. Door commands replace each
    // other, so only a toggle queued behind an absolute command can find the queue full. The one
    // before it is kept for a read-back
    const size_t limit = added.is_door() ? SIZE : (read_back ? SIZE - 1 : SIZE - 2);
    if (this->entries_.size() >= limit) {
        ESP_LOGW(TAG, "Command queue full, dropping %s", LOG_STR_ARG(CommandType_to_string(added.type)));
        const bool shown = added.type == CommandType::LIGHT || added.type == CommandType::LOCK;
        return change | (added.is_door() ? DOOR_DROPPED : (shown ? READ_BACK : 0));
    }
    this->entries_.push_back(added);
    if (added.is_door()) {
        // Door commands go ahead of every other kind
        size_t i = this->entries_.size() - 1;
        for (; i > 0 && !this->entries_[i - 1].is_door(); i--) {
            this->entries_[i] = this->entries_[i - 1];
        }
        this->entries_[i] = added;
    }
    return change;
}

uint8_t CommandQueue::drop_late_doors()
{
    bool any = false;
    for (auto& q : this->entries_) {
        q.marked = q.is_door() && q.nibble != static_cast<uint8_t>(DoorAction::STOP);
        if (q.marked) {
            ESP_LOGW(TAG, "Dropping %s: waited too long", LOG_STR_ARG(DoorAction_to_string(static_cast<DoorAction>(q.nibble))));
            any = true;
        }
    }
    return any ? this->remove_marked_(Removal::CANCELLED) : 0;
}

uint8_t CommandQueue::drop_late_locks()
{
    bool any = false;
    for (auto& q : this->entries_) {
        q.marked = q.type == CommandType::LOCK;
        if (q.marked) {
            ESP_LOGW(TAG, "Dropping %s: waited too long", LOG_STR_ARG(LockAction_to_string(static_cast<LockAction>(q.nibble))));
            any = true;
        }
    }
    return any ? this->remove_marked_(Removal::CANCELLED) | READ_BACK : 0;
}

uint8_t CommandQueue::cancel_doors()
{
    bool any = false;
    for (auto& q : this->entries_) {
        q.marked = q.is_door();
        any |= q.marked;
    }
    return any ? this->remove_marked_(Removal::CANCELLED) : 0;
}

void CommandQueue::pop_front()
{
    std::move(this->entries_.begin() + 1, this->entries_.end(), this->entries_.begin());
    this->entries_.resize(this->entries_.size() - 1);
}

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
