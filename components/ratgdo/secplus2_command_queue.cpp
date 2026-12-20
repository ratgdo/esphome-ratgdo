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

CommandQueue::Kind CommandQueue::kind_of(const Command& cmd)
{
    switch (cmd.type) {
    case CommandType::GET_STATUS:
    case CommandType::GET_OPENINGS:
    case CommandType::GET_PAIRED_DEVICES:
        return Kind::QUERY;
    case CommandType::DOOR_ACTION:
    case CommandType::LIGHT:
    case CommandType::LOCK:
        return cmd.nibble == TOGGLE_NIBBLE ? Kind::OTHER : Kind::ABSOLUTE;
    default:
        return Kind::OTHER;
    }
}

static void log_removed(ENUM_STR_RET name) { ESP_LOGD(TAG, "Removing queued %s", LOG_STR_ARG(name)); }

uint8_t CommandQueue::remove_door_()
{
    if (this->has_door()) {
        log_removed(DoorAction_to_string(static_cast<DoorAction>(this->door_.nibble)));
    }
    return this->drop_door_();
}

void CommandQueue::remove_(CommandType type)
{
    size_t kept = 0;
    for (size_t i = 0; i < this->entries_.size(); i++) {
        const Command q = this->entries_[i];
        if (q.type != type) {
            this->entries_[kept++] = q;
            continue;
        }
        log_removed(CommandType_to_string(type));
    }
    this->entries_.resize(kept);
}

uint8_t CommandQueue::add(const Command& added)
{
    const Kind kind = kind_of(added);
    if (added.type == CommandType::DOOR_ACTION) {
        const uint8_t change = this->remove_door_();
        this->door_ = added;
        return change;
    }
    if (kind == Kind::QUERY) {
        // Only among the queries at the tail: one behind another command reads what it changed
        for (size_t i = this->entries_.size(); i > 0 && kind_of(this->entries_[i - 1]) == Kind::QUERY; i--) {
            if (this->entries_[i - 1] == added) {
                return 0;
            }
        }
    } else if (kind == Kind::ABSOLUTE) {
        this->remove_(added.type);
    }
    if (this->entries_.size() >= SIZE) {
        ESP_LOGW(TAG, "Queue full, dropping %s", LOG_STR_ARG(CommandType_to_string(added.type)));
        return 0;
    }
    this->entries_.push_back(added);
    return 0;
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
