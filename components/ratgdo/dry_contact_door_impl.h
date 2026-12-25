#pragma once

// Definitions for DryContactDoor (dry_contact_door.h). dry_contact.cpp defines
// RATGDO_DRY_CONTACT_DOOR_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and the ESP_LOG macros. Host supplies ratgdo_ (door_state, received(),
// door_command_removed(), set_timeout(), and for the wall button button_state, log_ignored_(),
// input_gdo_pin_, flags_.wall_button_pending, flags_.wall_button_held_over and wall_button_ms_),
// tx_pin_, discrete_open_pin_ and discrete_close_pin_ (digital_write()).

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "beam_breaks_impl.h"
#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template<typename Host> void DryContactDoor<Host>::set_limit_(DoorState end, bool reached) {
  ESP_LOGD(TAG, "Set %s limit to %d", LOG_STR_ARG(end == DoorState::OPEN ? LOG_STR("open") : LOG_STR("close")),
           reached);
  limit_read(*this->parent_(), end, reached);
}

template<typename Host> void DryContactDoor<Host>::read_wall_button(uint32_t now) {
  // ratgdo's own press shorts the same line; ignore it through the release gap
  if (this->pressed_ != DoorAction::UNKNOWN) {
    return;
  }

  auto *parent = this->parent_();
  // The receive transistor inverts the control line: high while a button shorts it.
  // A line with no voltage, as with nothing wired to it, reads high too: no press counts until the
  // line was idle once (button_state no longer UNKNOWN).
  // received() stores button_state at once; only the entity's publishing is deferred.
  const ButtonState state = parent->input_gdo_pin_->digital_read() ? ButtonState::PRESSED : ButtonState::RELEASED;
  if (state == ButtonState::RELEASED) {
    parent->flags_.wall_button_held_over = false;
  }
  const ButtonState reported = *parent->button_state;
  if (state == reported || (state == ButtonState::PRESSED && reported == ButtonState::UNKNOWN)) {
    parent->flags_.wall_button_pending = false;
    return;
  }

  if (!parent->flags_.wall_button_pending) {
    parent->flags_.wall_button_pending = true;
    parent->wall_button_ms_ = static_cast<uint16_t>(now);
    return;
  }
  if (static_cast<uint16_t>(now - parent->wall_button_ms_) >= WALL_BUTTON_DEBOUNCE_MS) {
    parent->flags_.wall_button_pending = false;
    parent->received(state);
    if (state == ButtonState::PRESSED && !parent->flags_.wall_button_held_over) {
      wall_button_pressed(*parent);
    }
  }
}

template<typename Host> bool DryContactDoor<Host>::beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake) {
  auto &door = *this->parent_();
  return this->beam_.check(pulses, elapsed_ms, awake, state_at_end(*door.door_state), is_closing(door));
}

template<typename Host> void DryContactDoor<Host>::door_action(DoorAction action) {
  auto &door = *this->parent_();
  const DoorState end = end_shown(door);
  if ((action == DoorAction::OPEN && end == DoorState::OPEN) ||
      (action == DoorAction::CLOSE && end == DoorState::CLOSED)) {
    ESP_LOGW(TAG, "The door is already fully %s. Ignoring door action: %s",
             LOG_STR_ARG(action == DoorAction::OPEN ? LOG_STR("open") : LOG_STR("closed")),
             LOG_STR_ARG(DoorAction_to_string(action)));
    return;
  }

  // A wall button held through ratgdo's own press calls nothing off: a delayed close, a correction's
  // STOP or what waited for a stop can fall due while it is held
  if (door_command_blocked(door)) {
    door.log_ignored_(action);
    door.door_command_removed(action);
    direction_intended(door, 0);  // the wall button moves the door: nothing to correct
    return;
  }

  if (this->pressed_ != DoorAction::UNKNOWN) {
    // A press holds the line, or released it too recently for the opener to count another:
    // this one goes out after it, replacing any still waiting (the last press wins)
    ESP_LOGD(TAG, "Door action %s waits for the previous press to release", LOG_STR_ARG(DoorAction_to_string(action)));
    this->waiting_ = action;
    return;
  }

  if (press_ruled_out(door, action)) {
    this->waiting_ = action;  // called off as one that waited is
    this->cancel_queued_door_commands();
    return;
  }

  ESP_LOG1(TAG, "Door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
  this->press_(action);
}

template<typename Host> DoorAction DryContactDoor<Host>::cancel_queued_door_commands() {
  auto &door = *this->parent_();
  rerun_called_off(door, scheduler_ids::TIMEOUT_COMMAND_RERUN);
  const DoorAction removed = this->waiting_;
  if (removed != DoorAction::UNKNOWN) {
    this->waiting_ = DoorAction::UNKNOWN;
    door.door_command_removed(removed);
    waiting_press_called_off(door);
  }
  return removed;
}

template<typename Host> void DryContactDoor<Host>::press_(DoorAction action) {
  this->pressed_ = action;
  this->parent_()->flags_.wall_button_pending = false;  // start a fresh debounce after our press
  this->parent_()->flags_.wall_button_held_over = true;
  this->write_outputs_(action, true);
  door_press_out(*this->parent_(), action);
  this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_MS, [this] {
    this->write_outputs_(this->pressed_, false);
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_RELEASE_MS, [this] {
      if (this->waiting_ == DoorAction::UNKNOWN) {
        this->line_free_();  // nothing to hold back
        return;
      }
      after_obstruction_read<scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS>(
          *this->parent_(), this->waiting_, [](auto &door, DoorAction) { door.protocol_.line_free_(); });
    });
  });
}

template<typename Host> void DryContactDoor<Host>::line_free_() {
  this->pressed_ = DoorAction::UNKNOWN;
  const DoorAction waiting = this->waiting_;
  if (waiting != DoorAction::UNKNOWN) {
    // Cleared first: a press sent while this one goes out (a door state subscriber) waits
    // behind it, and is not taken for this one
    this->waiting_ = DoorAction::UNKNOWN;
    // Through the host, so the limit checks see the door as it is now
    this->host_()->door_action(waiting);
  }
}

template<typename Host> void DryContactDoor<Host>::write_outputs_(DoorAction action, bool level) {
  if (action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr) {
    this->host_()->discrete_open_pin_->digital_write(level);
  }
  if (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr) {
    this->host_()->discrete_close_pin_->digital_write(level);
  }
  this->host_()->tx_pin_->digital_write(level);  // Single button control
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_DOOR_IMPL
