#pragma once

// CommandQueue's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG

#ifdef RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL

#include "secplus2_command_queue.h"

#include <algorithm>

namespace esphome::ratgdo::secplus2 {

CommandQueue::Kind CommandQueue::kind_of(const Command& cmd)
{
    switch (cmd.type()) {
    case CommandType::GET_STATUS:
    case CommandType::GET_OPENINGS:
    case CommandType::GET_PAIRED_DEVICES:
        return Kind::QUERY;
    case CommandType::DOOR_ACTION:
    case CommandType::LIGHT:
    case CommandType::LOCK:
        return cmd.nibble() == TOGGLE_NIBBLE ? Kind::OTHER : Kind::ABSOLUTE;
    default:
        return Kind::OTHER;
    }
}

static void log_removed(ENUM_STR_RET name) { ESP_LOGD(TAG, "Removing queued %s", LOG_STR_ARG(name)); }

bool CommandQueue::cancel_door()
{
    if (this->has_door()) {
        log_removed(DoorAction_to_string(static_cast<DoorAction>(this->door_.nibble())));
    }
    return this->drop_door_();
}

void CommandQueue::erase_at_(uint8_t i)
{
    std::copy(this->entries_ + i + 1, this->entries_ + this->count_, this->entries_ + i);
    this->count_--;
}

void CommandQueue::remove_(CommandType type)
{
    for (uint8_t i = this->count_; i > 0; i--) {
        if (this->entries_[i - 1].type() == type) {
            log_removed(CommandType_to_string(type));
            this->erase_at_(i - 1);
        }
    }
}

bool CommandQueue::add(const Command& added)
{
    const Kind kind = kind_of(added);
    if (added.type() == CommandType::DOOR_ACTION) {
        const bool door_removed = this->cancel_door();
        this->door_ = added;
        return door_removed;
    }
    if (kind == Kind::QUERY) {
        // Only among the queries at the tail: one behind another command reads what it changed
        for (uint8_t i = this->count_; i > 0 && kind_of(this->entries_[i - 1]) == Kind::QUERY; i--) {
            if (this->entries_[i - 1] == added) {
                return false;
            }
        }
    } else if (kind == Kind::ABSOLUTE) {
        this->remove_(added.type());
    }
    if (this->count_ >= SIZE) {
        ESP_LOGW(TAG, "Queue full, dropping %s", LOG_STR_ARG(CommandType_to_string(added.type())));
        return false;
    }
    this->entries_[this->count_++] = added;
    return false;
}

void CommandQueue::pop_next()
{
    if (this->drop_door_() || this->count_ == 0) {
        return;
    }
    this->erase_at_(0);
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL
