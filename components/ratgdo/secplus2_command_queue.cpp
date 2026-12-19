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
        return this->nibble == TOGGLE_NIBBLE && !this->closes ? Kind::TOGGLE : Kind::ABSOLUTE;
    default:
        return Kind::OTHER;
    }
}

void CommandQueue::log_removed(ENUM_STR_RET name, Removal why)
{
    // A warning only for a command a busy line kept from going out
    esp_log_printf_(why == Removal::LATE ? ESPHOME_LOG_LEVEL_WARN : ESPHOME_LOG_LEVEL_DEBUG, TAG, __LINE__,
        ESPHOME_LOG_FORMAT("Removing queued %s: %s"), LOG_STR_ARG(name), LOG_STR_ARG(RemovalReasons::get_log_str(why)));
}

uint8_t CommandQueue::remove_door_(Removal why)
{
    if (!this->has_door()) {
        return 0;
    }
    log_removed(DoorAction_to_string(static_cast<DoorAction>(this->door_.nibble)), why);
    this->door_.type = CommandType::UNKNOWN;
    return DOOR_REMOVED;
}

uint8_t CommandQueue::remove_(Removal why, CommandType type, size_t only)
{
    size_t kept = 0;
    for (size_t i = 0; i < this->entries_.size(); i++) {
        const Entry q = this->entries_[i];
        if (q.type != type || (only != SIZE && i != only)) {
            this->entries_[kept++] = q;
            continue;
        }
        log_removed(CommandType_to_string(type), why);
    }
    if (kept == this->entries_.size()) {
        return 0;
    }
    this->entries_.resize(kept);
    return why == Removal::LATE ? READ_BACK : 0;
}

uint8_t CommandQueue::add(const Command& cmd, bool closes, uint16_t now)
{
    const Entry added(cmd, closes, now);
    const Kind kind = added.kind();
    if (added.is_door()) {
        if (kind == Kind::TOGGLE && this->has_door() && this->door_.kind() == Kind::TOGGLE) {
            return this->remove_door_(Removal::TOGGLED_BACK); // two toggles cancel
        }
        const uint8_t change = this->replace_door();
        this->door_ = added;
        return change;
    }
    if (kind == Kind::QUERY) {
        // Only among the queries at the tail: one behind another command reads what it changed
        for (size_t i = this->entries_.size(); i > 0 && this->entries_[i - 1].kind() == Kind::QUERY; i--) {
            if (this->entries_[i - 1] == added) {
                return 0;
            }
        }
    } else if (kind == Kind::TOGGLE) {
        // Two toggles cancel; behind an absolute command a toggle stays
        for (size_t i = this->entries_.size(); i > 0; i--) {
            const Entry& q = this->entries_[i - 1];
            if (q.type != added.type) {
                continue;
            }
            if (q.kind() != Kind::TOGGLE) {
                break;
            }
            // A STATUS between the two can have shown the first one's state: read it again
            this->remove_(Removal::TOGGLED_BACK, q.type, i - 1);
            return READ_BACK;
        }
    } else if (kind == Kind::ABSOLUTE) {
        this->remove_(Removal::REPLACED, added.type);
    }
    if (this->entries_.size() >= SIZE) {
        ESP_LOGW(TAG, "Queue full, dropping %s", LOG_STR_ARG(CommandType_to_string(added.type)));
        return 0;
    }
    this->entries_.push_back(added);
    return 0;
}

uint8_t CommandQueue::drop_late(uint16_t now)
{
    if (this->empty()) {
        return 0;
    }
    const Entry& next = this->next();
    uint16_t max_ms = DOOR_MAX_WAIT_MS;
    if (next.is_door() && next.nibble == static_cast<uint8_t>(DoorAction::STOP)) {
        max_ms = STOP_MAX_WAIT_MS;
    } else if (!next.is_door() && next.type != CommandType::LOCK) {
        return 0;
    }
    const uint16_t age = ms_since(next.queued_ms, now);
    if (age > DOOR_MAX_WAIT_MS && age <= max_ms && !this->door_.held) { // only a STOP waits longer
        this->door_.held = true; // the STOP still goes; what waits behind it does not
        return DOOR_REMOVED;
    }
    if (age <= max_ms) {
        return 0;
    }
    return next.is_door() ? this->remove_door_(Removal::LATE) : this->remove_(Removal::LATE, next.type, 0);
}

void CommandQueue::pop_next()
{
    if (this->empty()) {
        return;
    }
    if (this->has_door()) {
        this->door_.type = CommandType::UNKNOWN;
        return;
    }
    std::move(this->entries_.begin() + 1, this->entries_.end(), this->entries_.begin());
    this->entries_.resize(this->entries_.size() - 1);
}

} // namespace esphome::ratgdo::secplus2

#endif // PROTOCOL_SECPLUSV2
