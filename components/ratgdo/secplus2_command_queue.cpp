#include "esphome/core/defines.h"

#ifdef PROTOCOL_SECPLUSV2

#include "secplus2_command_queue.h"

#include <algorithm>

namespace esphome::ratgdo::secplus2 {

ESPHOME_LOG_TAG(TAG, "ratgdo_secplus2");

void CommandQueue::log_removed_(Removal why, CommandType type)
{
    const char* name = LOG_STR_ARG(CommandType_to_string(type));
    const char* reason = LOG_STR_ARG(RemovalReasons::get_log_str(why));
    if (is_drop_(why)) {
        ESP_LOGW(TAG, "Dropping %s: %s", name, reason);
    } else {
        ESP_LOGD(TAG, "Removing queued %s: %s", name, reason);
    }
}

CommandQueue::Change CommandQueue::remove_marked_(Removal why)
{
    // A toggle behind a removed absolute command of its type toggles from the state that one
    // would have set, so it goes too
    bool door_absolute_removed = false;
    bool light_absolute_removed = false;
    bool lock_absolute_removed = false;
    bool door_removed = false;
    bool light_or_lock_removed = false;
    size_t kept = 0;
    for (size_t i = 0; i < this->entries_.size(); i++) {
        const Entry q = this->entries_[i];
        const Kind kind = q.kind();
        bool& absolute_removed = q.is_door() ? door_absolute_removed
            : q.type == CommandType::LIGHT   ? light_absolute_removed
                                             : lock_absolute_removed;
        if (!q.marked && !(kind == Kind::TOGGLE && absolute_removed)) {
            this->entries_[kept++] = q;
            continue;
        }
        log_removed_(why, q.type);
        if (kind == Kind::ABSOLUTE) {
            absolute_removed = true;
        }
        door_removed = door_removed || q.is_door();
        light_or_lock_removed = light_or_lock_removed || q.is_light_or_lock();
    }
    this->entries_.resize(kept);
    Change change { };
    change.door_replaced = door_removed && why == Removal::REPLACED;
    change.door_dropped = door_removed && why != Removal::REPLACED;
    change.read_status = light_or_lock_removed;
    return change;
}

CommandQueue::Change CommandQueue::replace_type_(CommandType type)
{
    for (auto& q : this->entries_) {
        q.marked = q.type == type;
    }
    Change change = this->remove_marked_(Removal::REPLACED);
    change.read_status = false; // the newer command sets the state
    return change;
}

CommandQueue::Change CommandQueue::replace(const Command& cmd) { return this->replace_type_(cmd.type); }

CommandQueue::Change CommandQueue::add(const Command& cmd, uint16_t now, bool toggle_closes)
{
    const Entry added(cmd, now, toggle_closes);
    const Kind kind = added.kind();
    const size_t size = this->entries_.size();
    Change change { };
    if (kind == Kind::QUERY) {
        // Only among the queries at the tail: a query behind another command (a light, a clear of
        // the paired devices) reads what that command changed
        for (size_t i = size; i > 0 && this->entries_[i - 1].kind() == Kind::QUERY; i--) {
            if (this->entries_[i - 1].command() == cmd) {
                return change;
            }
        }
    } else if (kind == Kind::TOGGLE) {
        // A toggle undoes a queued toggle: neither goes out. Behind an absolute command it stays,
        // as it toggles from where that one leaves off
        size_t last = size;
        while (last > 0 && this->entries_[last - 1].type != added.type) {
            last--;
        }
        if (last > 0 && this->entries_[last - 1].kind() == Kind::TOGGLE) {
            this->entries_[last - 1].marked = true;
            change = this->remove_marked_(Removal::TOGGLED_BACK);
            change.read_status = false; // the state is where it was
            return change;
        }
    } else if (kind == Kind::ABSOLUTE) {
        change = this->replace_type_(added.type);
    }

    if (this->full()) {
        // A door command makes room: a Stop is never lost. Anything else is dropped itself
        if (!added.is_door() || !this->make_room_for_door_(change)) {
            log_removed_(Removal::QUEUE_FULL, added.type);
            change.read_status |= added.is_light_or_lock();
            return change;
        }
    }
    // Door commands go ahead of every other kind, behind the door commands already queued
    size_t doors = 0;
    while (doors < this->entries_.size() && this->entries_[doors].is_door()) {
        doors++;
    }
    this->entries_.push_back(added);
    if (added.is_door()) {
        for (size_t i = this->entries_.size() - 1; i > doors; i--) {
            this->entries_[i] = this->entries_[i - 1];
        }
        this->entries_[doors] = added;
    }
    return change;
}

bool CommandQueue::make_room_for_door_(Change& change)
{
    // First the oldest query: it is safe to ask again
    for (auto& q : this->entries_) {
        if (q.kind() == Kind::QUERY) {
            q.marked = true;
            change |= this->remove_marked_(Removal::QUEUE_FULL);
            return true;
        }
    }
    // Then the oldest light or lock command, with the toggles behind it; its state is read back
    for (auto& q : this->entries_) {
        if (q.is_light_or_lock()) {
            q.marked = true;
            change |= this->remove_marked_(Removal::QUEUE_FULL);
            return true;
        }
    }
    // Then the oldest other command. A learn pair or a run of paired device clears goes whole:
    // half of one would leave the opener in a state nobody asked for
    const size_t size = this->entries_.size();
    for (size_t i = 0; i < size; i++) {
        if (this->entries_[i].is_door()) {
            continue;
        }
        const CommandType type = this->entries_[i].type;
        const bool sequence = type == CommandType::LEARN || type == CommandType::CLEAR_PAIRED_DEVICES;
        this->entries_[i].marked = true;
        for (size_t j = i + 1; sequence && j < size && this->entries_[j].type == type; j++) {
            this->entries_[j].marked = true;
        }
        change |= this->remove_marked_(Removal::QUEUE_FULL);
        return true;
    }
    return false;
}

CommandQueue::Change CommandQueue::cancel_doors()
{
    for (auto& q : this->entries_) {
        q.marked = q.is_door();
    }
    return this->remove_marked_(Removal::CANCELLED);
}

CommandQueue::Change CommandQueue::drop_stale(uint16_t now)
{
    // Queries and other commands still go out however late
    for (auto& q : this->entries_) {
        const Kind kind = q.kind();
        q.marked = (kind == Kind::ABSOLUTE || kind == Kind::TOGGLE) && short_ms_since(q.queued_ms, now) > MAX_WAIT_MS;
    }
    return this->remove_marked_(Removal::WAITED_TOO_LONG);
}

CommandQueue::Change CommandQueue::drop_toggle_closes()
{
    for (auto& q : this->entries_) {
        q.marked = q.toggle_closes;
    }
    return this->remove_marked_(Removal::CANCELLED);
}

bool CommandQueue::has_room(uint8_t needed, const LogString* what) const
{
    const size_t free = SIZE - this->entries_.size();
    if (free >= needed) {
        return true;
    }
    ESP_LOGW(TAG, "Command queue full, not starting %s: needs %u, %u free", LOG_STR_ARG(what), needed,
        static_cast<unsigned>(free));
    return false;
}

void CommandQueue::pop_front()
{
    std::move(this->entries_.begin() + 1, this->entries_.end(), this->entries_.begin());
    this->entries_.resize(this->entries_.size() - 1);
}

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
