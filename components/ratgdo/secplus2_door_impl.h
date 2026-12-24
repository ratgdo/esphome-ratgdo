#pragma once

// Secplus2Door's definitions, included once by secplus2.cpp (the guard keeps them out of ESPHome's
// main.cpp), which supplies TAG and the Host

#ifdef RATGDO_SECPLUS2_DOOR_IMPL

#include "esphome/core/helpers.h"
#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

template<typename Host> void Secplus2Door<Host>::door_action(DoorAction action) {
  if (action == DoorAction::UNKNOWN) {
    return;
  }
  this->queue_command_(door_press(action));
}

// A known light or lock state is sent as such, so a newer command replaces it in the queue; only an
// unknown one toggles
template<typename Host> void Secplus2Door<Host>::state_command_(CommandType type, uint8_t action, uint8_t shown) {
  static_assert(static_cast<uint8_t>(LightState::ON) == static_cast<uint8_t>(LightAction::ON) &&
                    static_cast<uint8_t>(LockState::LOCKED) == static_cast<uint8_t>(LockAction::LOCK) &&
                    static_cast<uint8_t>(LightState::UNKNOWN) == TOGGLE_NIBBLE &&
                    static_cast<uint8_t>(LockState::UNKNOWN) == TOGGLE_NIBBLE,
                "a known state is the action that names it; UNKNOWN is the toggle");
  if (action == TOGGLE_NIBBLE) {
    action = shown;
  }
  if (action > TOGGLE_NIBBLE) {
    return;  // UNKNOWN
  }
  this->queue_command_(Command(type, action));
}

template<typename Host> void Secplus2Door<Host>::motor_on_received_() {
  if (!state_moving(*this->parent_()->door_state) && !this->press_out_.unanswered()) {
    this->read_status_in_(CONFIRM_STATE_MS);
  }
}

template<typename Host> void Secplus2Door<Host>::read_status_in_(uint32_t delay_ms) {
  auto *ratgdo = this->parent_();
  ratgdo->set_timeout(scheduler_ids::TIMEOUT_DOOR_CONFIRM_STATE, delay_ms, [ratgdo] {
    ratgdo->full_move_start = 0;  // a move the answer shows began earlier: too short to learn from
    ratgdo->query_status();
  });
}

template<typename Host> void Secplus2Door<Host>::query_paired_devices(PairedDevice kind) {
  ESP_LOGV(TAG, "Query paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
  this->queue_command_(Command(CommandType::GET_PAIRED_DEVICES, static_cast<uint8_t>(kind)));
}

template<typename Host> void Secplus2Door<Host>::query_paired_devices() {
  for (uint8_t kind = static_cast<uint8_t>(PairedDevice::ALL); kind <= static_cast<uint8_t>(PairedDevice::ACCESSORY);
       kind++) {
    this->query_paired_devices(static_cast<PairedDevice>(kind));
  }
}

// Wipes paired devices from the opener's memory, then reads back the status and the counts
template<typename Host> void Secplus2Door<Host>::clear_paired_devices(PairedDevice kind) {
  if (kind == PairedDevice::UNKNOWN) {
    return;
  }
  if (!this->fits_(kind == PairedDevice::ALL ? CLEAR_ALL_PACKETS : CLEAR_ONE_PACKETS)) {
    return;
  }
  ESP_LOGW(TAG, "Clear paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
  // The opener has no clear for all of them: one clear per kind
  const bool all = kind == PairedDevice::ALL;
  for (uint8_t k = static_cast<uint8_t>(all ? PairedDevice::REMOTE : kind);
       k <= static_cast<uint8_t>(all ? PairedDevice::ACCESSORY : kind); k++) {
    this->queue_command_(clear_paired_command(static_cast<PairedDevice>(k)));
  }
  this->query_status();
  if (all) {
    this->query_paired_devices();
  } else {
    this->query_paired_devices(kind);
  }
}

template<typename Host> void Secplus2Door<Host>::learn_(uint8_t second_nibble) {
  if (!this->fits_(LEARN_PACKETS)) {
    return;
  }
  this->queue_command_(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
  this->queue_command_(Command(CommandType::LEARN, second_nibble));
  this->query_status();
}

// A sequence goes out whole or not at all: half a clear or a learn press leaves the opener half done
template<typename Host> bool Secplus2Door<Host>::fits_(size_t packets) {
  if (this->queue_.room() < packets) {
    ESP_LOGW(TAG, "Queue too full for %u commands", static_cast<unsigned>(packets));
    return false;
  }
  return true;
}

template<typename Host> bool Secplus2Door<Host>::sync_pass_() {
  if (this->door_flags_.sync_probe_unanswered && !this->door_flags_.sync_settled &&
      this->host_()->loop_time_() - this->sync_probe_ms_ >= SYNC_ANSWER_WAIT_MS) {
    // After a crash the saved counter can be behind the opener's, which then ignores us: jump ahead
    // once. An answering opener needs none
    static_assert(MAX_CODES_WITHOUT_FLASH_WRITE == 60, "the log says +60");
    ESP_LOGW(TAG, "Sync unanswered, rolling code +60");
    this->host_()->increment_rolling_code_counter_(MAX_CODES_WITHOUT_FLASH_WRITE);
    this->door_flags_.sync_settled = true;
  }

  const auto *ratgdo = this->parent_();
  bool synced = true;
  if (*ratgdo->door_state == DoorState::UNKNOWN) {
    this->query_status();
    synced = false;
  }
  if (*ratgdo->openings == 0) {
    this->query_openings();
    synced = false;
  }
  // &= rather than &&: && would stop at the first unknown count and skip the later queries
  synced &= this->sync_paired_(*ratgdo->paired_total, PairedDevice::ALL);
  synced &= this->sync_paired_(*ratgdo->paired_remotes, PairedDevice::REMOTE);
  synced &= this->sync_paired_(*ratgdo->paired_keypads, PairedDevice::KEYPAD);
  synced &= this->sync_paired_(*ratgdo->paired_wall_controls, PairedDevice::WALL_CONTROL);
  synced &= this->sync_paired_(*ratgdo->paired_accessories, PairedDevice::ACCESSORY);
  if constexpr (RATGDO_BATTERY_STATE_OBSERVED) {
    if (synced) {
      this->query_battery();
    }
  }
  return !synced;
}

template<typename Host> bool Secplus2Door<Host>::sync_paired_(uint8_t count, PairedDevice kind) {
  if (count != PAIRED_DEVICES_UNKNOWN) {
    return true;
  }
  this->query_paired_devices(kind);
  return false;
}

template<typename Host> void Secplus2Door<Host>::apply_(DoorAction removed) {
  if (removed != DoorAction::UNKNOWN) {
    this->parent_()->door_command_removed(removed);
  }
  this->clear_line_busy_if_idle_();
}

template<typename Host> void Secplus2Door<Host>::queue_command_(const Command &cmd) {
  ESP_LOGV(TAG, "Send command: %s, data: %02X.%02X.%02X", LOG_STR_ARG(CommandType_to_string(cmd.type())), cmd.byte2,
           cmd.byte1, cmd.nibble());
  const bool was_idle = !this->has_queued_packet_();
  this->apply_(this->queue_.add(cmd));
  if (was_idle) {
    // Only loop() sends: wake it rather than wait a loop interval
    this->host_()->wake_loop_();
  }
}

template<typename Host> DoorAction Secplus2Door<Host>::cancel_queued_door_commands() {
  const DoorAction removed = this->queue_.cancel_door();
  this->apply_(removed);
  return removed;
}

template<typename Host> void Secplus2Door<Host>::line_busy_(uint32_t now) {
  if (!this->door_flags_.line_busy) {
    this->door_flags_.line_busy = true;
    this->door_flags_.collision_logged = false;
    this->line_busy_since_ms_ = now;
  } else if (now - this->line_busy_since_ms_ >= LINE_BUSY_WARN_MS) {
    // The opener is gone: nothing queued is wanted by the time it is back. Not latched: each wait
    // warns again
    static_assert(LINE_BUSY_WARN_MS == 10000, "the log says 10s");
    ESP_LOGW(TAG, "Line busy for 10s, GDO connected? Dropping queued commands");
    if (this->door_flags_.release_pending) {
      // The opener saw the press's code: the next command takes the one after it
      this->door_flags_.release_pending = false;
      this->host_()->increment_rolling_code_counter_(1);
    }
    this->apply_(this->queue_.clear());  // nothing is left queued, so this frees the line
    this->host_()->queue_flushed_();
  }
}

template<typename Host> bool Secplus2Door<Host>::transmit_queued_(uint32_t now) {
  if (now - this->last_tx_ms_ < TX_MIN_GAP_MS) {
    return true;
  }
  // The release keeps the press's code: a sync can move the counter in between
  Command cmd;
  uint32_t code;
  uint8_t intent = 0;  // a press's DoorAction as queued, before DoorControl picked what goes out
  if (this->door_flags_.release_pending) {
    cmd = door_release(this->door_flags_.press_nibble);
    code = this->press_code_;
  } else {
    cmd = this->queue_.next();
    code = this->host_()->rolling_code_();
    if (!this->send_due_(cmd, intent)) {
      return true;
    }
  }
  const bool probe = is_sync_probe(cmd);  // a release is a DOOR_ACTION
  if (!this->host_()->transmit_packet_(cmd, code)) {
    this->line_busy_(now);
    if (!this->door_flags_.collision_logged) {
      // Once per wait; a wait to read first is no collision
      this->door_flags_.collision_logged = true;
      ESP_LOGD(TAG, "Collision detected, waiting to send packet");
    }
    return false;
  }
  this->last_tx_ms_ = now;
  this->door_flags_.line_busy = false;
  if (probe && !this->door_flags_.sync_probe_unanswered) {
    // A sync counts as unanswered only once a sync query went out and its answer is overdue
    this->door_flags_.sync_probe_unanswered = true;
    this->sync_probe_ms_ = now;
  }
  if (this->door_flags_.release_pending) {
    this->door_flags_.release_pending = false;
  } else {
    this->queue_.pop_next();
  }
  this->host_()->packet_sent_(cmd);
  if (cmd.is_door_press()) {
    this->door_flags_.release_pending = true;
    this->door_flags_.press_nibble = cmd.nibble();
    this->press_code_ = code;
    door_press_sent(*this->parent_(), static_cast<DoorAction>(intent), now);
  } else {
    this->host_()->increment_rolling_code_counter_(1);
  }
  return false;
}

template<typename Host> void Secplus2Door<Host>::handle_command_(const Command &cmd) {
  auto *ratgdo = this->parent_();
  switch (cmd.type()) {
    case CommandType::STATUS:
      this->status_received_(cmd);
      if (to_DoorState(cmd.nibble(), DoorState::UNKNOWN) == DoorState::CLOSED) {
        ratgdo->close_refused = CloseRefusedState::NO;  // the OBST_2 that says so is sent once and may be lost
      }
      return;
    case CommandType::LIGHT:
      ratgdo->received(to_LightAction(cmd.nibble(), LightAction::UNKNOWN));
      return;
    case CommandType::MOTOR_ON:
      ratgdo->received(MotorState::ON);
      this->motor_on_received_();
      return;
    case CommandType::DOOR_ACTION:
      ratgdo->received((cmd.byte1 & 1) == DOOR_BUTTON_PRESSED ? ButtonState::PRESSED : ButtonState::RELEASED);
      return;
    case CommandType::MOTION:
      ratgdo->received(MotionState::DETECTED);
      return;
    case CommandType::OPENINGS:
    case CommandType::PAIRED_DEVICES:
      this->count_received_(cmd);
      return;
    case CommandType::BATTERY_STATUS:
      this->battery_received_(cmd.byte1);
      return;
    case CommandType::OBST_1:
      this->beam_received_(cmd.byte2);
      return;
    case CommandType::OBST_2:
      ratgdo->close_refused = (cmd.byte2 & CLOSE_REFUSED) != 0 ? CloseRefusedState::YES : CloseRefusedState::NO;
      return;
    default:
      this->host_()->other_packet_received_(cmd);
      return;
  }
}

template<typename Host> void Secplus2Door<Host>::status_received_(const Command &cmd) {
  auto *ratgdo = this->parent_();
  this->sync_reply_received();  // asked for or not, the opener is listening
  const DoorState door_state = to_DoorState(cmd.nibble(), DoorState::UNKNOWN);
  ratgdo->received(door_state);
  ratgdo->received(to_LightState((cmd.byte2 >> 1) & 1, LightState::UNKNOWN));
  ratgdo->received(to_LockState((cmd.byte2 & 1), LockState::UNKNOWN));
  const ObstructionState obstruction = to_ObstructionState((cmd.byte1 >> 6) & 1, ObstructionState::UNKNOWN);
  if (!this->door_flags_.beam_reported ||
      (obstruction == ObstructionState::CLEAR && !this->door_flags_.beam_broken)) {  // see beam_received_()
    ratgdo->received(obstruction);
  }
  ratgdo->received(to_LearnState((cmd.byte2 >> 5) & 1, LearnState::UNKNOWN));
  if constexpr (RATGDO_BATTERY_STATE_OBSERVED) {
    this->check_battery_(cmd.byte1);
  }
}

template<typename Host> void Secplus2Door<Host>::count_received_(const Command &cmd) {
  this->sync_reply_received();
  if (cmd.type() == CommandType::OPENINGS) {
    this->parent_()->received(Openings{encode_uint16(cmd.byte1, cmd.byte2), cmd.nibble()});
  } else {
    this->parent_()->received(PairedDeviceCount{to_PairedDevice(cmd.nibble(), PairedDevice::UNKNOWN), cmd.byte2});
  }
}

template<typename Host> void Secplus2Door<Host>::beam_received_(uint8_t value) {
  if (value & BEAM_BROKEN) {
    this->door_flags_.beam_reported = true;
    this->door_flags_.beam_broken = true;
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_BEAM_BROKEN, BEAM_STATUS_LAG_MS, [this] {
      if (this->door_flags_.beam_broken) {
        this->door_flags_.beam_broken = false;
        this->query_status();
      }
    });
    this->parent_()->received(ObstructionState::OBSTRUCTED);
  } else if (value == BEAM_CLEAR && this->door_flags_.beam_reported) {
    this->door_flags_.beam_broken = false;
    this->parent_()->received(ObstructionState::CLEAR);
  }
}

template<typename Host> void Secplus2Door<Host>::battery_received_(uint8_t value) {
  BatteryState state = to_BatteryState(value, BatteryState::UNKNOWN);
  if (state == BatteryState::POWER_LOST) {
    state = BatteryState::ON_BATTERY;
  } else if (state == BatteryState::CHARGE_STARTED) {
    state = BatteryState::CHARGING;
  }
  auto *ratgdo = this->parent_();
  ratgdo->cancel_timeout(scheduler_ids::TIMEOUT_BATTERY_QUERY);  // it reported by itself
  const BatteryState last = this->door_flags_.battery_reported;
  this->door_flags_.battery_reported = state;
  // After a power cut a charge is expected, so it shows at once
  if (state == BatteryState::NO_BATTERY || (state == BatteryState::CHARGING && !on_battery(*ratgdo->battery_state))) {
    if (state != last) {  // on a repeat the wait goes on: wall controls ask whenever someone walks by
      ESP_LOGD(TAG, "Battery %s, shown if it lasts", LOG_STR_ARG(BatteryState_to_string(state)));
      ratgdo->set_timeout(scheduler_ids::TIMEOUT_BATTERY_SETTLED, BATTERY_SETTLED_MS,
                          [ratgdo, state] { ratgdo->received(state); });
    }
    return;
  }
  if (state == BatteryState::UNKNOWN) {
    ESP_LOGD(TAG, "Battery state 0x%02X is not known", value);
  }
  ratgdo->cancel_timeout(scheduler_ids::TIMEOUT_BATTERY_SETTLED);
  ratgdo->received(state);
}

template<typename Host> void Secplus2Door<Host>::check_battery_(uint8_t status_byte1) {
  if (on_battery(this->door_flags_.battery_reported) != ((status_byte1 & STATUS_ON_BATTERY) != 0)) {
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_BATTERY_QUERY, BATTERY_REPORT_LAG_MS,
                                 [this] { this->query_battery(); });
  }
}

template<typename Host> bool Secplus2Door<Host>::send_due_(Command &cmd, uint8_t &intent) {
  if (cmd.type() == CommandType::DOOR_ACTION) {
    // door_press_due() picks what goes out, or cancels it
    intent = cmd.nibble();
    const DoorAction due = door_press_due(*this->parent_(), static_cast<DoorAction>(intent));
    if (due != DoorAction::UNKNOWN) {
      cmd.set_nibble(static_cast<uint8_t>(due));
      return true;
    }
    this->apply_(this->queue_.cancel_door());
    return false;
  }
  if (this->host_()->packet_due_(cmd)) {
    return true;
  }
  this->queue_.pop_next();
  this->clear_line_busy_if_idle_();
  return false;
}

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_SECPLUS2_DOOR_IMPL
