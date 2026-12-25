#pragma once

// CommandQueue's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG

#ifdef RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL

#include "secplus2_command_queue.h"

#include <algorithm>

namespace esphome::ratgdo::secplus2 {

CommandQueue::WhenQueued CommandQueue::when_queued(const Command &cmd) {
  switch (cmd.type()) {
    case CommandType::GET_STATUS:
    case CommandType::GET_OPENINGS:
    case CommandType::GET_PAIRED_DEVICES:
    case CommandType::GET_BATTERY:
    case CommandType::TTC_GET_STATE:
    case CommandType::TTC_GET_LIMIT:
    case CommandType::TTC_GET_COUNTDOWN:
      return WhenQueued::DROP_REPEAT;
    case CommandType::LIGHT:
    case CommandType::LOCK:
    case CommandType::TTC_STATE:
      return WhenQueued::REPLACE;
    default:
      return WhenQueued::KEEP_BOTH;
  }
}

static void log_removed(const LogString *name) { ESP_LOGD(TAG, "Removing queued %s", LOG_STR_ARG(name)); }

DoorAction CommandQueue::cancel_door() {
  if (this->has_door()) {
    log_removed(DoorAction_to_string(static_cast<DoorAction>(this->door_.nibble())));
  }
  return this->drop_door_();
}

void CommandQueue::erase_at_(uint8_t i) {
  std::copy(this->entries_ + i + 1, this->entries_ + this->count_, this->entries_ + i);
  this->count_--;
}

void CommandQueue::remove(CommandType type) {
  for (uint8_t i = this->count_; i > 0; i--) {
    if (this->entries_[i - 1].type() == type) {
      log_removed(CommandType_to_string(type));
      this->erase_at_(i - 1);
    }
  }
}

DoorAction CommandQueue::add(const Command &added) {
  if (added.type() == CommandType::DOOR_ACTION) {
    const DoorAction removed = this->cancel_door();
    this->door_ = added;
    return removed;
  }
  const WhenQueued rule = when_queued(added);
  if (rule == WhenQueued::DROP_REPEAT) {
    // Only among the queries at the tail: one behind another command reads what it changed
    for (uint8_t i = this->count_; i > 0 && when_queued(this->entries_[i - 1]) == WhenQueued::DROP_REPEAT; i--) {
      if (this->entries_[i - 1].same_query(added)) {
        return DoorAction::UNKNOWN;
      }
    }
  } else if (rule == WhenQueued::REPLACE) {
    this->remove(added.type());
  }
  if (this->count_ >= SIZE) {
    ESP_LOGW(TAG, "Queue full, dropping %s", LOG_STR_ARG(CommandType_to_string(added.type())));
    return DoorAction::UNKNOWN;
  }
  this->entries_[this->count_++] = added;
  return DoorAction::UNKNOWN;
}

void CommandQueue::pop_next() {
  // Nothing left: an automation on the log line of the packet being sent can cancel the door's command
  if (this->drop_door_() == DoorAction::UNKNOWN && this->count_ != 0) {
    this->erase_at_(0);
  }
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_SECPLUS2_COMMAND_QUEUE_IMPL
