#pragma once

// Secplus2Door's definitions, compiled once, by secplus2.cpp, which supplies TAG and the Host

#ifdef RATGDO_IMPL

#include "esphome/core/helpers.h"
#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

// Calls f with the kind, or with each one from REMOTE to ACCESSORY for ALL
template<typename F> void for_each_paired_kind(PairedDevice kind, F f) {
  const bool all = kind == PairedDevice::ALL;
  const auto last = static_cast<unsigned>(all ? PairedDevice::ACCESSORY : kind);
  auto k = static_cast<unsigned>(all ? PairedDevice::REMOTE : kind);
  do {
    f(static_cast<PairedDevice>(k));
  } while (k++ < last);
}

template<typename Host> void Secplus2Door<Host>::door_action(DoorAction action) {
  this->queue_command_(door_press(action));
}

template<typename Host> void Secplus2Door<Host>::motor_on_received_() {
  if (!state_moving(*this->parent_()->door_state) && !this->press_out_.unanswered()) {
    this->read_status_in_(CONFIRM_STATE_MS);
  }
}

template<typename Host> void Secplus2Door<Host>::read_status_in_(uint32_t delay_ms) {
  auto *ratgdo = this->parent_();
  ratgdo->set_timeout(scheduler_ids::TIMEOUT_DOOR_CONFIRM_STATE, delay_ms, [ratgdo] {
    ratgdo->move_start_missed();  // the answer may show it
    ratgdo->query_status();
  });
}

template<typename Host> void Secplus2Door<Host>::query_paired_(PairedDevice kind) {
  ESP_LOGV(TAG, "Query paired devices of type: %s", LOG_STR_ARG(PairedDevice_to_string(kind)));
  this->queue_command_(Command(CommandType::GET_PAIRED_DEVICES, static_cast<uint8_t>(kind)));
}

template<typename Host> void Secplus2Door<Host>::query_paired_devices(PairedDevice kind) {
  if (kind == PairedDevice::ALL) {
    this->query_paired_(kind);  // the total
  }
  for_each_paired_kind(kind, [this](PairedDevice k) { this->query_paired_(k); });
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
  for_each_paired_kind(kind, [this](PairedDevice k) { this->queue_command_(clear_paired_command(k)); });
  this->query_status();
  this->query_paired_devices(kind);
}

template<typename Host> void Secplus2Door<Host>::end_light_checks_() {
  if (this->light_checks_left_ != 0) {
    this->light_checks_left_ = 0;
    this->drop_queued_(CommandType::LIGHT);  // one sent again: set_light() leaves no checks
  }
}

template<typename Host> void Secplus2Door<Host>::light_packet_sent_(const Command &cmd) {
  if (cmd.type() == CommandType::DOOR_ACTION) {
    this->end_light_checks_();
  } else if (cmd.type() == CommandType::LIGHT) {
    if (this->light_checks_left_ == 0) {
      this->light_checks_left_ = LIGHT_CHECKS;
    }
    this->light_read_ = false;
    this->parent_()->received(light_for(cmd.nibble() != 0));  // an older STATUS may have come while it waited
    this->read_light_later_();
  }
}

template<typename Host> void Secplus2Door<Host>::read_light_later_() {
  this->parent_()->set_timeout(scheduler_ids::TIMEOUT_LIGHT_CHECK, LIGHT_CHECK_MS, [this] {
    if (this->light_checks_left_ != 0) {
      this->light_checks_left_--;
      this->read_light_later_();
    } else if (this->light_read_) {
      return;
    }
    this->light_read_ = true;
    this->query_status();
  });
}

template<typename Host> void Secplus2Door<Host>::light_received_(LightState reported, DoorState door_state) {
  auto *ratgdo = this->parent_();
  if (state_moving(door_state) || door_state == DoorState::UNKNOWN || reported == *ratgdo->light_state) {
    this->end_light_checks_();
  }
  const uint8_t left = this->light_checks_left_;
  if (left == 0) {
    ratgdo->received(reported);
  } else if (this->light_read_) {
    this->light_read_ = false;
    ESP_LOGD(TAG, "Light ignored, sending it again");
    if (left < LIGHT_CHECKS - 1) {
      // One too far ahead is taken with the next code, so this one is behind
      this->host_()->increment_light_code_(LIGHT_CODES_SKIPPED);
    }
    this->queue_command_(Command(CommandType::LIGHT, reported == LightState::OFF));
  }
}

template<typename Host> void Secplus2Door<Host>::query_status() { this->queue_command_(CommandType::GET_STATUS); }

template<typename Host> void Secplus2Door<Host>::query_openings() { this->queue_command_(CommandType::GET_OPENINGS); }

template<typename Host> void Secplus2Door<Host>::set_learn(bool on) {
  if (!this->fits_(LEARN_PACKETS)) {
    return;
  }
  this->queue_command_(Command(CommandType::LEARN, LEARN_NIBBLE_IDLE));
  this->queue_command_(Command(CommandType::LEARN, on ? LEARN_NIBBLE_ACTIVATE : LEARN_NIBBLE_IDLE));
  this->query_status();
}

template<typename Host> void Secplus2Door<Host>::sync() {
  this->parent_()->cancel_timeout(scheduler_ids::TIMEOUT_SYNC);
  this->sync_started();
  this->sync_helper_();
  this->host_()->sync_ttc();
}

template<typename Host> void Secplus2Door<Host>::sync_helper_() {
  if (!this->sync_pass_()) {
    return;
  }

  // Still not synced at the last retry: notify failure
  const uint8_t retries = this->door_flags_.sync_retries;
  if (retries == SYNC_RETRIES) {
    ESP_LOGW(TAG, "Triggering sync failed actions.");
    this->parent_()->sync_failed();
    return;
  }
  uint32_t delay_ms = SYNC_DELAY_START_MS;
  for (uint8_t i = SYNC_RETRIES_PER_DELAY; i <= retries; i += SYNC_RETRIES_PER_DELAY) {
    delay_ms += delay_ms / 2;
  }
  this->door_flags_.sync_retries = retries + 1;
  // Capture only this so the callback stays within the scheduler's inline storage
  this->parent_()->set_timeout(scheduler_ids::TIMEOUT_SYNC, delay_ms, [this]() { this->sync_helper_(); });
}

template<typename Host> bool Secplus2Door<Host>::sync_pass_() {
  if (this->door_flags_.sync_probe_unanswered && !this->door_flags_.sync_settled &&
      this->sync_probe_ms_.age(this->host_()->loop_time_()) >= SYNC_ANSWER_WAIT_MS) {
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
  for_each_paired_count(*ratgdo, [this, &synced](PairedDevice kind, const auto &count)
                                     ESPHOME_ALWAYS_INLINE { synced &= this->sync_paired_(*count, kind); });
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
  this->query_paired_(kind);
  return false;
}

template<typename Host> void Secplus2Door<Host>::handle_command_(const Command &cmd) {
  auto *ratgdo = this->parent_();
  if (cmd.type() != CommandType::STATUS) {
    // A button, motion, the motor: the light may change for another reason. Any packet, as it takes less flash: the
    // light is still read
    this->end_light_checks_();
  }
  switch (cmd.type()) {
    case CommandType::STATUS:
      this->status_received_(cmd);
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
      if (*ratgdo->light_state == LightState::OFF) {
        this->query_status();  // the motion may have turned it on
      }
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
      this->host_()->ttc_received_(cmd);
      return;
  }
}

template<typename Host> void Secplus2Door<Host>::status_received_(const Command &cmd) {
  auto *ratgdo = this->parent_();
  this->sync_reply_received();  // asked for or not, the opener is listening
  const DoorState door_state = to_DoorState(cmd.nibble(), DoorState::UNKNOWN);
  ratgdo->received(door_state);
  this->light_received_(light_for((cmd.byte2 & STATUS_LIGHT_ON) != 0), door_state);
  ratgdo->received(lock_for((cmd.byte2 & STATUS_LOCKED) != 0));
  const ObstructionState obstruction = obstruction_for((cmd.byte1 & STATUS_BEAM_CLEAR) == 0);
  if (!this->door_flags_.beam_reported ||
      (obstruction == ObstructionState::CLEAR && !this->door_flags_.beam_broken)) {  // see beam_received_()
    ratgdo->received(obstruction);
  }
  const LearnState learn_state = (cmd.byte2 & STATUS_LEARNING) != 0 ? LearnState::ACTIVE : LearnState::INACTIVE;
  if (ratgdo->received(learn_state) && learn_state == LearnState::INACTIVE) {
    ratgdo->query_paired_devices();  // after learning, one may be new or gone; also at the first STATUS
  }
  if constexpr (RATGDO_BATTERY_STATE_OBSERVED) {
    this->check_battery_(cmd.byte1);
  }
  if (door_state == DoorState::CLOSED) {
    ratgdo->close_refused = CloseRefusedState::NO;  // the OBST_2 that says so is sent once and may be lost
  }
}

template<typename Host> void Secplus2Door<Host>::count_received_(const Command &cmd) {
  this->sync_reply_received();
  auto *ratgdo = this->parent_();
  if (cmd.type() == CommandType::PAIRED_DEVICES) {
    ratgdo->received(PairedDeviceCount{to_PairedDevice(cmd.nibble(), PairedDevice::UNKNOWN), cmd.byte2});
  } else if (cmd.nibble() == 0 || *ratgdo->openings != 0) {
    ratgdo->received(Openings{encode_uint16(cmd.byte1, cmd.byte2)});
  } else {
    ESP_LOGD(TAG, "Ignoring openings, not from our request");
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
      ESP_LOGD(TAG, "Battery: %s, shown if it lasts", LOG_STR_ARG(BatteryStateLabels::get_log_str(state)));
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

}  // namespace esphome::ratgdo::secplus2

#endif  // RATGDO_IMPL
