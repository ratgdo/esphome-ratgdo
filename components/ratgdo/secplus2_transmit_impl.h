#pragma once

// Secplus2Transmit's definitions, compiled once, by secplus2.cpp, which supplies TAG and the Host

#ifdef RATGDO_IMPL

#include "secplus2_transmit.h"

namespace esphome::ratgdo::secplus2 {

// A sequence goes out whole or not at all: half a clear or a learn press leaves the opener half done
template<typename Host> bool Secplus2Transmit<Host>::fits_(size_t packets) {
  if (this->queue_.room() < packets) {
    ESP_LOGW(TAG, "Queue too full for %u commands", static_cast<unsigned>(packets));
    return false;
  }
  return true;
}

template<typename Host> void Secplus2Transmit<Host>::apply_(DoorAction removed) {
  if (removed != DoorAction::UNKNOWN) {
    this->parent_()->door_command_removed(removed);
  }
  this->clear_line_busy_if_idle_();
}

template<typename Host> void Secplus2Transmit<Host>::queue_command_(const Command &cmd) {
  ESP_LOGV(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type())), cmd.byte2,
           cmd.byte1, cmd.nibble());
  const bool was_idle = !this->has_queued_packet_();
  this->apply_(this->queue_.add(cmd));
  if (was_idle) {
    // Only loop() sends: wake it rather than wait a loop interval
    this->host_()->wake_loop_();
  }
}

template<typename Host> DoorAction Secplus2Transmit<Host>::cancel_queued_door_commands() {
  const DoorAction removed = this->queue_.cancel_door();
  this->apply_(removed);
  return removed;
}

template<typename Host> void Secplus2Transmit<Host>::line_busy_(uint32_t now) {
  if (!this->tx_flags_.line_busy) {
    this->tx_flags_.line_busy = true;
    this->tx_flags_.collision_logged = false;
    this->line_busy_since_ms_.set(now);
  } else if (this->line_busy_since_ms_.age(now) >= LINE_BUSY_WARN_MS) {
    // The opener is gone: nothing queued is wanted by the time it is back. Not latched: each wait
    // warns again
    static_assert(LINE_BUSY_WARN_MS == 10000, "the log says 10s");
    ESP_LOGW(TAG, "Line busy for 10s, GDO connected? Dropping queued commands");
    if (this->tx_flags_.release_pending) {
      // The opener saw the press's code: the next command takes the one after it
      this->tx_flags_.release_pending = false;
      this->host_()->increment_rolling_code_counter_(1);
    }
    this->apply_(this->queue_.clear());  // nothing is left queued, so this frees the line
    this->light_check_ =
        this->light_check_ !=
        0;  // read once more: its query may be dropped. Only once, or a dead line would get one each time
    this->host_()->ttc_queue_flushed_();
  }
}

template<typename Host> bool Secplus2Transmit<Host>::send_due_(Command &cmd, DoorAction &intent) {
  if (cmd.type() == CommandType::DOOR_ACTION) {
    // door_press_due() picks what goes out, or cancels it
    intent = cmd.door_action();
    const DoorAction due = Host::door_press_due(*this->parent_(), intent);
    if (due != DoorAction::UNKNOWN) {
      cmd = door_press(due, due == DoorAction::CLOSE && Host::close_warns(*this->parent_()));
      return true;
    }
    this->cancel_queued_door_commands();
    return false;
  }
  if (this->host_()->ttc_send_due_(cmd)) {
    return true;
  }
  this->queue_.pop_next();
  this->clear_line_busy_if_idle_();
  return false;
}

template<typename Host> bool Secplus2Transmit<Host>::transmit_queued_(uint32_t now) {
  if (this->last_tx_ms_.age(now) < TX_MIN_GAP_MS) {
    return true;
  }
  // The release keeps the press's code: a sync can move the counter in between
  Command cmd;
  uint32_t code;
  DoorAction intent = DoorAction::UNKNOWN;  // a press as queued, before door_press_due()
  if (this->tx_flags_.release_pending) {
    cmd = door_release(this->tx_flags_.press_nibble, this->tx_flags_.press_warns);
    code = this->press_code_;
  } else {
    cmd = this->queue_.next();
    code = this->host_()->rolling_code_(cmd.type());
    if (!this->send_due_(cmd, intent)) {
      return true;
    }
  }
  if (!this->host_()->transmit_packet_(cmd, code)) {
    this->line_busy_(now);
    if (!this->tx_flags_.collision_logged) {
      // Once per wait; a wait to read first is no collision
      this->tx_flags_.collision_logged = true;
      ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    }
    return false;
  }
  this->last_tx_ms_.set(now);
  this->tx_flags_.line_busy = false;
  if (this->tx_flags_.release_pending) {
    this->tx_flags_.release_pending = false;
  } else {
    this->queue_.pop_next();
  }
  this->host_()->sync_packet_sent_(cmd, now);
  this->host_()->ttc_packet_sent_(cmd);
  if (cmd.is_door_press()) {
    this->tx_flags_.release_pending = true;
    this->tx_flags_.press_nibble = cmd.nibble();
    this->press_code_ = code;
    Host::door_press_sent(*this->parent_(), intent, cmd.byte2 == DOOR_AFTER_WARNING, now);
    this->host_()->end_light_checks_();
  } else if (cmd.type() == CommandType::LIGHT) {
    this->host_()->light_sent_(cmd);
  } else {
    this->host_()->increment_rolling_code_counter_(1);
  }
  return false;
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_IMPL
