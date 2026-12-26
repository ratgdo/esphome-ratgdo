#pragma once
// Definitions of DoorEncoder (door_encoder.h), for a board with an encoder. Compiled once, with
// DoorControl's, by door_control.cpp, which defines RATGDO_DOOR_ENCODER_IMPL (the guard keeps them out of
// ESPHome's main.cpp).
//
// Besides Host, the code uses the names from outside it that door_control_impl.h lists. Through Host it
// also calls ESPHome-shaped members: encoder_sensor_->publish_state(), encoder_pref_,
// set_timeout() and cancel_timeout(). It makes that preference with global_preferences and fnv1_hash_extend().
#if defined(RATGDO_DOOR_ENCODER_IMPL) && defined(RATGDO_USE_ENCODER)

#include "door_control.h"
#include "door_encoder.h"

#include "esphome/components/sensor/sensor.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

// Motion from rest is shown once it lasted REPORT_WAIT_MS and the count is this many steps from
// where the door sat: a door settling a step at an end, and back, has not moved
static constexpr int16_t ENC_MOTION_MIN_STEPS = 2;

// Each call takes a slot of its own on ESP8266
static ESPPreferenceObject make_encoder_preference() {
  // fnv1_hash() of the name, at compile time so that ESP8266 keeps no copy of it in RAM. The assert guards the
  // key: with another one the saved calibration is lost
  static constexpr uint32_t KEY = fnv1_hash_extend(FNV1_OFFSET_BASIS, "ratgdo_encoder");
  static_assert(KEY == 0x5695e3f7);
  return global_preferences->make_preference<RATGDOEncoderSettings>(KEY);
}

template<typename Host> void DoorEncoder<Host>::set_encoder_sensor(esphome::sensor::Sensor *s) {
  this->host_()->encoder_sensor_ = s;
  // Only to take its slot, so that no value saved after it moves. Saves go to setup_encoder_sensor()'s
  // preference, so this one is never loaded: from ESPHome 2027.1.0 a load looks for the value in every
  // slot and moves it to its own, which would leave an old copy here for a later update to find
  make_encoder_preference();
}

template<typename Host> void DoorEncoder<Host>::encoder_calibration_loaded(const RATGDOEncoderSettings &saved) {
  auto &host = *this->host_();
  host.encoder_.load(saved);
  // With both ends known the count tells whether it is at the closed one, when a report asks
  protocol_t<Host>::restored_at_boot(host, host.encoder_.calibrated());
}

template<typename Host> void DoorEncoder<Host>::setup_encoder_sensor(esphome::sensor::Sensor *s) {
  auto &encoder = this->host_()->encoder_;
  this->host_()->encoder_sensor_ = s;
  this->host_()->encoder_pref_ = make_encoder_preference();
  RATGDOEncoderSettings saved;
  if (this->host_()->encoder_pref_.load(&saved)) {
    this->encoder_calibration_loaded(saved);
    ESP_LOGD(TAG, "Encoder: loaded cal min=%d max=%d last=%d min_cal=%d max_cal=%d", encoder.min_count(),
             encoder.max_count(), encoder.count(), saved.min_calibrated, saved.max_calibrated);
  } else {
    ESP_LOGD(TAG, "Encoder: no saved calibration");
  }
}

template<typename Host>
void DoorEncoder<Host>::set_manually_operated_state_publisher(void (*fn)(ManuallyOperatedState)) {
  this->host_()->manually_operated_state.subscribe(fn);
}

template<typename Host> bool DoorEncoder<Host>::report_past_end_(DoorState reported) {
  if constexpr (!protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    auto &host = *this->host_();
    const auto &encoder = host.encoder_;
    const bool closing = reported == DoorState::CLOSING;
    const DoorState end = end_for(!closing);
    if (state_moving(reported) && encoder.calibrated() &&
        (host.dropped_past_end_ == end ||
         (*host.door_state == end && (closing ? encoder.steps_to_closed() : encoder.steps_to_open()) <= 1))) {
      host.dropped_past_end_ = end;
      ESP_LOGV(TAG, "Dropping protocol state %s: the door was at that end", LOG_STR_ARG(DoorState_to_string(reported)));
      return true;
    }
    if (host.dropped_past_end_ != reported) {
      host.dropped_past_end_ = DoorState::UNKNOWN;
    }
  }
  return false;
}

template<typename Host> bool DoorEncoder<Host>::report_received_(DoorState door_state) {
  auto &host = *this->host_();
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    host.encoder_motion_onset_ms_ = 0;
    return false;  // the encoder's own state, and no report it could disagree with
  }
  const bool changed = host.protocol_door_state_ != door_state;
  host.protocol_door_state_ = door_state;

  if (changed || state_moving(door_state) || door_state == host.encoder_door_state_) {
    host.encoder_motion_onset_ms_ = 0;  // Protocol caught up, clear any pending manual operation trip
    host.manually_operated_state = ManuallyOperatedState::NO;
    return false;
  }
  if (*host.manually_operated_state == ManuallyOperatedState::YES) {
    ESP_LOGW(TAG, "Dropping protocol state %s due to latched manual operation",
             LOG_STR_ARG(DoorState_to_string(door_state)));
    return true;
  }
  return false;
}

template<typename Host> MoveTimes DoorEncoder<Host>::move_times_(uint32_t now) {
  MoveTimes times{now, now};
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    auto &host = *this->host_();
    // The encoder reports an end when its stopped watchdog fires, or a command finds the
    // door there; it got there at its last step
    times.arrived_ms = host.encoder_.last_step_ms();
    // and started at its first step, half a second before the motion is reported
    if (host.encoder_motion_onset_ms_ != 0) {
      times.began_ms = host.encoder_motion_onset_ms_;
    }
  }
  return times;
}

template<typename Host> uint32_t DoorEncoder<Host>::stop_wait_ms_(uint32_t answer_ms) {
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    auto &host = *this->host_();
    if (host.door_pending_ != DoorPending::STOP && host.encoder_.moving()) {
      // The stopped watchdog always ends a move, however long the door coasts. With no move
      // under way (the opener ignored the command) nothing will fire it: keep the expiry
      return STOP_WAIT_ENDS_WITH_MOVE;
    }
    // Not re-armed by later steps: a door restarted from the wall can be stopped again
    return answer_ms + host.encoder_.stopped_wait_ms();
  }
  return answer_ms;
}

template<typename Host> void DoorEncoder<Host>::show_arrived_() {
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    auto &host = *this->host_();
    // Not with a command waiting for the stop: it would go out ahead of the one that replaces it
    if (!host.door_command_pending() && host.encoder_.calibrated() && host.encoder_.arrived_at(millis())) {
      this->check_encoder_stopped();
    }
  }
}

template<typename Host> bool DoorEncoder<Host>::move_starting_() {
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    // Two steps the same way, not a one-step wobble at an end; or a press went out to start it
    auto &host = *this->host_();
    return host.encoder_.moving_steadily_at(millis()) || protocol_t<Host>::press_unanswered(host);
  }
  return false;
}

template<typename Host> bool DoorEncoder<Host>::stop_missed_() {
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    return this->host_()->encoder_.stop_missed();
  }
  return false;
}

template<typename Host> bool DoorEncoder<Host>::motion_lasted_() {
  auto &host = *this->host_();
  const uint32_t now = millis();
  if (host.encoder_motion_onset_ms_ == 0) {
    host.encoder_motion_onset_ms_ = now;
  }
  return now - host.encoder_motion_onset_ms_ > protocol_t<Host>::REPORT_WAIT_MS &&
         (!state_at_rest(*host.door_state) || host.encoder_.steps_from_rest() >= ENC_MOTION_MIN_STEPS);
}

template<typename Host> void DoorEncoder<Host>::encoder_received(const DoorState door_state) {
  auto &host = *this->host_();
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    if (state_moving(door_state) && state_at_rest(*host.door_state) && !this->motion_lasted_()) {
      return;
    }
    host.set_resolved_door_state(door_state);  // before the onset goes: move_times_() reads it
    host.encoder_motion_onset_ms_ = 0;
    return;
  }
  host.encoder_door_state_ = door_state;

  auto proto_state = host.protocol_door_state_;

  if (proto_state == DoorState::UNKNOWN) {
    host.set_resolved_door_state(door_state);
    return;
  }

  if (state_moving(door_state) && state_at_rest(proto_state)) {
    if (this->motion_lasted_()) {
      host.manually_operated_state = ManuallyOperatedState::YES;
      host.set_resolved_door_state(door_state);
    }
  } else {
    host.encoder_motion_onset_ms_ = 0;
    // The opener reports its own ends, unless the door was moved by hand
    if (state_at_rest(door_state) && *host.manually_operated_state == ManuallyOperatedState::YES) {
      host.set_resolved_door_state(door_state);
      protocol_t<Host>::encoder_end_inferred(host, door_state);
    }
  }
}

// A STOP, or any pulse while the door moves, can stop it mid-travel: not an end to learn
template<typename Host> void DoorEncoder<Host>::press_sent_(DoorAction action) {
  auto &host = *this->host_();
  const uint32_t now = millis();
  const DoorState state = *host.door_state;
  const bool moving = state_moving(state) || host.encoder_.moving_at(now);
  // Pending: a press that stops a door not shown moving yet (press_going_out())
  if (action == DoorAction::STOP || moving ||
      (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE && host.door_command_pending())) {
    host.encoder_.stop_sent(now);
  }
}

template<typename Host> void DoorEncoder<Host>::on_encoder_update(int16_t raw) {
  auto &host = *this->host_();
  const int16_t delta = host.encoder_.count_to(raw);
  host.encoder_sensor_->publish_state(static_cast<float>(raw));
  protocol_t<Host>::encoder_step(host, delta);

  if (host.encoder_.step(delta, millis())) {
    if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
      if (command_waits(host.door_pending_)) {
        // A command queued while the door was at rest kept a bounded expiry; now that the door
        // moves (a STOP pulse can start a resting door), the stopped watchdog ends the move
        host.cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
      }
    }
  }

  ESP_LOGD(TAG, "Encoder: step=%d min=%d max=%d", raw, host.encoder_.min_count(), host.encoder_.max_count());

  const bool calibrated = host.encoder_.calibrated();
  if (calibrated) {
    host.set_door_position(host.encoder_.moving_position());
  }

  // As the only source, a calibration move reports motion too, so a Stop is accepted
  const bool report_motion = protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE || calibrated;
  // A step that arms the motion wait records where the door sat before it
  if (host.encoder_motion_onset_ms_ == 0) {
    host.encoder_.rest_at(static_cast<int16_t>(raw - delta));
  }
  if (report_motion) {
    // The way of the move, not of the latest step, so that oscillation noise does not flip the
    // reported door state or cancel the move-to-position timer
    const DoorState in_motion = way_for(host.encoder_.opening());

    // Check if the door moved in the opposite direction from what was commanded
    protocol_t<Host>::correct_direction(host, in_motion);
    this->encoder_received(in_motion);
  }
  // Back where the door sat, still shown at rest: the wait ends, so a move after it times from
  // its own first step
  if (host.encoder_.steps_from_rest() == 0 && state_at_rest(*host.door_state)) {
    host.encoder_motion_onset_ms_ = 0;
  }

  // Re-arm the stopped watchdog after the last pulse
  host.set_timeout(scheduler_ids::TIMEOUT_ENCODER_STOPPED, host.encoder_.stopped_wait_ms(),
                   [this] { this->check_encoder_stopped(); });
}

template<typename Host>
inline void ESPHOME_ALWAYS_INLINE DoorEncoder<Host>::learn_end_at_stop_(bool decreasing, DoorState boundary_state) {
  auto &host = *this->host_();
  // Calibrating: the first stop at this end learns it; a later one, before the other end
  // was seen, learns it again
  const bool first = !host.encoder_.end_known(decreasing);
  host.encoder_.learn_end(decreasing);
  this->encoder_received(boundary_state);
  ESP_LOGD(TAG, "Encoder: %s %s boundary %s %d", LOG_STR_ARG(first ? LOG_STR("initial") : LOG_STR("re-set")),
           LOG_STR_ARG(decreasing ? LOG_STR("lower(min)") : LOG_STR("upper(max)")),
           LOG_STR_ARG(first ? LOG_STR("set to") : LOG_STR("to")), host.encoder_.count());
}

template<typename Host>
inline void ESPHOME_ALWAYS_INLINE DoorEncoder<Host>::check_ends_at_stop_(bool decreasing, DoorState boundary_state,
                                                                         bool stop_commanded) {
  auto &host = *this->host_();
  // Both boundaries calibrated. If this stop was triggered by TIMEOUT_MOVE_TO_POSITION
  // (a mid-travel position command) the door may have landed within 1 step of a
  // boundary purely by coincidence. Skip snap/extension so we don't corrupt calibration.
  // Otherwise check if we stopped within 1 pulse of a limit.
  // The end the door is at, and whether it stopped past the one it was moving towards
  DoorState at_end = DoorState::STOPPED;
  const bool past_end = host.encoder_.past_end(decreasing);
  if (!host.encoder_.take_position_stop()) {
    at_end = host.encoder_.end_here();
    if (at_end == DoorState::STOPPED && past_end) {
      at_end = boundary_state;
    }
  }
  // The end moves only when the door stopped there moving towards it; a wobble that last
  // moved away from it is still at rest there, and the end is kept. So it is when ratgdo stopped
  // the door a step short of it, but not past it: the end is at least that far
  if (at_end == boundary_state && (!stop_commanded || past_end)) {
    host.encoder_.learn_end(decreasing);
    ESP_LOGI(TAG, "Encoder: %s boundary %s to %d (min=%d max=%d)", LOG_STR_ARG(DoorState_to_string(at_end)),
             LOG_STR_ARG(past_end ? LOG_STR("extended") : LOG_STR("snapped")), host.encoder_.count(),
             host.encoder_.min_count(), host.encoder_.max_count());
  }
  if constexpr (!protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    // Moved by hand for less than REPORT_WAIT_MS: the opener still has the door at the end it left
    const DoorState proto_state = host.protocol_door_state_;
    if (at_end == DoorState::STOPPED && host.encoder_motion_onset_ms_ != 0 && state_at_end(proto_state) &&
        proto_state != boundary_state && host.encoder_.steps_from_rest() >= ENC_MOTION_MIN_STEPS) {
      host.manually_operated_state = ManuallyOperatedState::YES;
    }
  }
  this->encoder_received(at_end);
}

template<typename Host> void DoorEncoder<Host>::check_encoder_stopped() {
  auto &host = *this->host_();
  ESP_LOGI(TAG, "Encoder stopped: step=%d min=%d max=%d dir=%d", host.encoder_.count(), host.encoder_.min_count(),
           host.encoder_.max_count(), host.encoder_.direction());
  if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
    // Called before its time: shown as arrived, or a press starts the next move
    host.cancel_timeout(TIMEOUT_ENCODER_STOPPED);
    // The door is at rest, however it stopped (the wall button, even in a move's first steps): a
    // move's timer would now restart it. A move queued behind a STOP arms its own below
    host.cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
  }

  // Use the direction of the move rather than of its last step, so that
  // magnet-hover oscillations at a limit do not corrupt boundary classification.
  const bool decreasing = host.encoder_.direction() < 0;
  const DoorState boundary_state = end_for(host.encoder_.opening());

  // A stop ratgdo sent (Stop, a pulse while the door moves, a position timer, a correction) is
  // mid-travel
  const bool stop_commanded = host.encoder_.take_stop_sent();
  // None: the calibration was reset with the door at rest (reset_encoder_calibration())
  const bool moved = host.encoder_.moving();
  // While calibrating, a wobble's few steps learn no end
  const bool wobble = !host.encoder_.end_move(stop_commanded);

  // A stale intent from a previous ratgdo command must not trigger the wrong-direction correction
  // on a subsequent wall-control command
  protocol_t<Host>::direction_intended(host, 0);

  const bool calibrating = !host.encoder_.ends_known();
  if (!moved || (calibrating && (stop_commanded || wobble))) {
    // Calibrating: an end is only learned where a move stopped by itself, and not from a door at
    // rest that shifted a step or two, still where it is shown. The count is saved, so a reboot
    // resumes from where the door is
    host.encoder_.position_stop_called_off();
    const DoorState shown = *host.door_state;
    this->encoder_received(moved && (stop_commanded || !state_at_rest(shown)) ? DoorState::STOPPED : shown);
  } else if (calibrating) {
    this->learn_end_at_stop_(decreasing, boundary_state);
  } else {
    this->check_ends_at_stop_(decreasing, boundary_state, stop_commanded);
  }

  // Wherever the door stopped: a restart begins from the count saved
  this->encoder_save_();
}

template<typename Host> void DoorEncoder<Host>::encoder_save_() {
  const RATGDOEncoderSettings s = this->host_()->encoder_.settings();
  this->host_()->encoder_pref_.save(&s);
}

template<typename Host> void DoorEncoder<Host>::reset_encoder_calibration() {
  auto &host = *this->host_();
  host.encoder_.reset();
  // A move under way keeps its direction: the stopped watchdog still ends it, and learns the end the
  // door was moving towards. At rest a step can be the door settling, away from the end it is at:
  // its direction goes, and the watchdog learns no end from it. So do the gaps of a move whose end
  // the opener reported before the watchdog: they would make a move of the next step
  if (state_at_rest(*host.door_state)) {
    host.encoder_.forget_move();
  }
  this->encoder_save_();
  host.encoder_sensor_->publish_state(0.0f);
  ESP_LOGI(TAG, "Encoder calibration and step counter cleared; will re-learn on next full open/close cycle");
}

template<typename Host> void DoorEncoder<Host>::turn_direction_around_() {
  auto &host = *this->host_();
  host.encoder_.set_reversed(!host.encoder_.reversed());
  ESP_LOGI(TAG, "Auto-calibrated encoder direction: reverse_encoder=%d", host.encoder_.reversed());

  if (state_moving(host.encoder_door_state_)) {
    host.encoder_door_state_ = way_for(host.encoder_door_state_ == DoorState::CLOSING);
  }
}

template<typename Host> void DoorEncoder<Host>::recalculate_encoder_state() {
  auto &host = *this->host_();
  if (!host.encoder_.calibrated()) {
    if constexpr (protocol_t<Host>::ENCODER_IS_ONLY_DOOR_SOURCE) {
      // With one end learned, the door at rest at an end is there
      const bool lower = host.encoder_.end_known(true);
      if (state_at_end(*host.door_state) && lower != host.encoder_.end_known(false)) {
        host.received(end_for(lower == host.encoder_.reversed()));
      }
    }
    return;
  }
  host.set_door_position(host.encoder_.position());

  ESP_LOGI(TAG, "Encoder: step=%d min=%d max=%d dist_closed=%d dist_open=%d reversed=%d", host.encoder_.count(),
           host.encoder_.min_count(), host.encoder_.max_count(), host.encoder_.steps_to_closed(),
           host.encoder_.steps_to_open(), host.encoder_.reversed());

  // The encoder's state, not the opener's: an end it shows is read again
  const DoorState state = host.encoder_.end_here();
  host.received(state, /* from_opener= */ false);
  protocol_t<Host>::encoder_end_inferred(host, state);
}

template<typename Host> void DoorEncoder<Host>::encoder_sync() {
  auto &host = *this->host_();
  // Power-loss detection: if the saved position is outside calibrated bounds,
  // the door was moved while powered off. Clear calibration and re-learn.
  // The ends are the lowest and highest step counts whatever encoder_.reversed()
  // says; it only picks which of them is the closed end.
  if (host.encoder_.take_first_update()) {
    if (host.encoder_.outside_ends()) {
      ESP_LOGW(TAG, "Encoder moved while powered off; clearing calibration");
      this->reset_encoder_calibration();
    }
    // Publish the NVS-restored position
    host.encoder_sensor_->publish_state(static_cast<float>(host.encoder_.count()));
  }
  if (host.encoder_.calibrated()) {
    this->recalculate_encoder_state();
  } else {
    ESP_LOGD(TAG, "Encoder not yet calibrated; door state unknown");
  }
}

}  // namespace esphome::ratgdo

#endif  // RATGDO_DOOR_ENCODER_IMPL && RATGDO_USE_ENCODER
