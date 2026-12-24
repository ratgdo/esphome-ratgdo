#pragma once

// Definitions for DryContactDoor (dry_contact_door.h). dry_contact.cpp defines
// RATGDO_DRY_CONTACT_DOOR_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and the ESP_LOG macros. Host supplies ratgdo_ (door_state, received(),
// door_command_removed(), set_timeout(), and for the wall button button_state, log_ignored_(),
// input_gdo_pin_, flags_.wall_button_pending, flags_.wall_button_held_over and wall_button_ms_),
// tx_pin_, discrete_open_pin_ and discrete_close_pin_ (digital_write()).

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "dry_contact_door.h"

#include <algorithm>

namespace esphome::ratgdo::dry_contact {

template <typename Host>
void DryContactDoor<Host>::set_limit_(bool open, bool state)
{
    ESP_LOGD(TAG, "Set %s limit to %d", LOG_STR_ARG(open ? LOG_STR("open") : LOG_STR("close")), state);
    Limit& limit = open ? this->limits_.open : this->limits_.close;
    Limit& other = open ? this->limits_.close : this->limits_.open;
    limit.last = limit.reached;
    other.last = false;
    limit.reached = state;
    this->drop_waiting_stop_(state);
    this->send_door_state();
#ifndef RATGDO_USE_ENCODER
    // The switch can release after the press that stopped the door went out. That report has just started a
    // position estimate, which is ended here
    if (this->parent_()->door_pending_ != DoorPending::NONE && this->waiting_ != DoorAction::STOP) {
        this->parent_()->cancel_position_sync_callbacks();
    }
#endif
}

template <typename Host>
void DryContactDoor<Host>::read_wall_button(uint32_t now)
{
    // ratgdo's own press shorts the same line; ignore it through the release gap
    if (this->pressed_ != DoorAction::UNKNOWN) {
        return;
    }

    auto* parent = this->parent_();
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
            wall_button_pressed_(*parent);
        }
    }
}

template <typename Host>
void DryContactDoor<Host>::send_door_state()
{
    if (this->limits_.open.reached) {
        this->door_state_ = DoorState::OPEN;
    } else if (this->limits_.close.reached) {
        this->door_state_ = DoorState::CLOSED;
    } else if (this->limits_.close.last) {
        this->door_state_ = DoorState::OPENING;
    } else if (this->limits_.open.last) {
        this->door_state_ = DoorState::CLOSING;
    } else if (this->door_state_ != DoorState::UNKNOWN) {
        // Neither limit is reached and neither just changed (a sync rereads them): nothing new,
        // and the door may have stopped since the move this cached
        return;
    }

    this->parent_()->received(this->door_state_);
}

// While the door is closing, a check more than BEAM_BREAK_MARGIN below the learned pulse rate is a
// beam break: someone walking through it still leaves a few pulses, so the zero-pulse obstructed
// check misses it, while the opener reverses the door. The rate is a block average of the last
// PULSE_AVERAGE_CHECKS clear checks, leaving out only the beam breaks, so whenever the door is not
// closing it follows the sensor, also after a drop in its pulse rate.
// A check with no pulses, or before the sensor has settled awake, is left to the zero-pulse
// asleep/obstructed check, so a sleeping sensor never reads as a beam break. The rate carries
// over a sleep, so a sensor that sleeps between moves is checked once it settles awake in a close;
// one that now pulses slower is learned while the door opens, or at rest if it stays awake. One
// that slows down just before a close reads as a beam break for SLOWER_SENSOR_CHECKS (about 1 s),
// then its rate is taken from those checks alone. A partial blockage held that long looks the same and
// is learned too, so its report clears after about 1 s, but never as a rate so low that no later
// check could read as a beam break: those runs keep reading as one.
// A beam break reported while closing (opener_reversed_()) holds, its checks starting no run toward
// learning a slower sensor, whatever the door does meanwhile (the opener's pause, its reversal, a
// close it makes on its own), until a check reads clear, the door reaches OPEN or CLOSED, or HOLD_MS
// pass. A sensor that slowed down during the close is learned at rest at the end, or once that
// bound is up.
template <typename Host>
bool DryContactDoor<Host>::beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake)
{
    const DoorState state = *this->parent_()->door_state;
    if (state == DoorState::OPEN || state == DoorState::CLOSED) {
        this->hold_left_ms_ = 0;
    }
    const bool held = this->hold_left_ms_ != 0;
    this->hold_left_ms_ -= std::min<uint32_t>(this->hold_left_ms_, elapsed_ms);
    if (this->blocked_ms_ != BREAK_COUNTED) {
        // The learned rate says how long the pulses counted took; with none learned yet only a check
        // without a pulse counts
        const uint32_t rate = this->pulse_average_; // whole pulses: at most 3 ms a check too short
        const uint32_t seen_ms = rate != 0 ? pulses * OBSTRUCTION_CHECK_PERIOD / rate : pulses * elapsed_ms;
        if (seen_ms < elapsed_ms) {
            this->blocked_ms_ = std::min<uint32_t>(this->blocked_ms_ + elapsed_ms - seen_ms, BREAK_COUNTED - 1);
        }
    }
    if (!awake || pulses == 0) {
        // A sleeping or fully blocked sensor is left to the zero-pulse check
        this->clear_low_run_();
        return false;
    }
    const bool closing = held || closing_(*this->parent_());
    if (!closing) {
        this->clear_low_run_();
    }
    const float pulses_per_check = static_cast<float>(pulses) * OBSTRUCTION_CHECK_PERIOD / elapsed_ms;
    if (closing && this->pulse_average_ > 0) {
        // A beam break holds until a check reads a pulse above the threshold, so a rate sitting on
        // the threshold does not report and clear on every other check
        const bool low = pulses_per_check < this->pulse_average_ - BEAM_BREAK_MARGIN + (this->low_history_ & 1);
        this->low_history_ = ((this->low_history_ << 1) | low) & ((1UL << SLOWER_SENSOR_WINDOW) - 1);
        if (this->low_history_ == 0) {
            // no beam break in the window: the run, if any, is over
            this->low_sum_ = 0;
            this->low_checks_ = 0;
        }
        if (low) {
            if (held) {
                this->clear_low_run_(); // no run toward a slower sensor, see above
                this->low_history_ = 1; // the beam break holds
                return true;
            }
            this->low_sum_ += pulses_per_check;
            this->low_checks_++;
            if (__builtin_popcount(this->low_history_) < SLOWER_SENSOR_CHECKS) {
                return true;
            }
            // Below the rate for longer than anyone takes to walk through the beam: the sensor
            // pulses slower than the rate learned at rest, so take its rate from the beam break
            // checks of this run, leaving out the clear checks between them
            const float slower = this->low_sum_ / this->low_checks_;
            this->clear_low_run_();
            if (slower < OBSTRUCTION_PULSES_LOWER_LIMIT + BEAM_BREAK_MARGIN) {
                this->low_history_ = 1; // the beam break holds
                return true; // too few pulses to learn as a rate: still a beam break
            }
            this->set_pulse_average_(slower);
            ESP_LOGD(TAG, "Obstruction sensor pulses slower than learned, %.1f per check", this->pulse_average_);
        }
    }
    if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
        this->hold_left_ms_ = 0; // the beam is clear, also with no rate learned yet
        this->pulse_sum_ += pulses_per_check;
        if (++this->pulse_checks_ == PULSE_AVERAGE_CHECKS) {
            this->set_pulse_average_(this->pulse_sum_ / PULSE_AVERAGE_CHECKS);
        }
    }
    return false;
}

template <typename Host>
void DryContactDoor<Host>::door_action(DoorAction action)
{
    // Encoder builds have no limit switches (limits_ is never updated): the calibrated door_state
    // says whether the door is at an end
#ifdef RATGDO_USE_ENCODER
    const DoorState state = *this->parent_()->door_state;
    const bool at_end = (action == DoorAction::OPEN && state == DoorState::OPEN) || (action == DoorAction::CLOSE && state == DoorState::CLOSED);
#else
    // Not while a press has just sent the door away from the limit it still shows: an Open then turns or
    // stops the closing door. The other way, DoorControl sends a STOP before the Close
    const bool at_end = !this->leaving_ && (action == DoorAction::OPEN ? this->limits_.open.reached : action == DoorAction::CLOSE && this->limits_.close.reached);
#endif
    if (at_end) {
        ESP_LOGW(TAG, "The door is already fully %s. Ignoring door action: %s", LOG_STR_ARG(action == DoorAction::OPEN ? LOG_STR("open") : LOG_STR("closed")), LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }

    auto& door = *this->parent_();
    // A wall button held through ratgdo's own press calls nothing off: a delayed close, a correction's
    // STOP or what waited for a stop can fall due while it is held
    if (door_command_blocked(door)) {
        door.log_ignored_(action);
        door.door_command_removed(action);
        direction_intended(door, 0); // the wall button moves the door: nothing to correct
        return;
    }

    if (this->pressed_ != DoorAction::UNKNOWN) {
        // A press holds the line, or released it too recently for the opener to count another:
        // this one goes out after it, replacing any still waiting (the last press wins)
        ESP_LOGD(TAG, "Door action %s waits for the previous press to release", LOG_STR_ARG(DoorAction_to_string(action)));
        this->waiting_ = action;
        return;
    }

    if (press_ruled_out_(door, action)) {
        this->waiting_ = action; // called off as one that waited is
        this->cancel_queued_door_commands();
        return;
    }

    ESP_LOG1(TAG, "Door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
    this->press_(action);
}

template <typename Host>
DoorAction DryContactDoor<Host>::cancel_queued_door_commands()
{
    auto& door = *this->parent_();
    if constexpr (!ENCODER_FITTED) {
        door.cancel_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN);
    }
    const DoorAction removed = this->waiting_;
    if (removed != DoorAction::UNKNOWN) {
        this->waiting_ = DoorAction::UNKNOWN;
        door.door_command_removed(removed);
        if constexpr (ENCODER_FITTED) {
            if (door.moving_(*door.door_state)) {
                // The press called off set its own direction: the door goes the way the last press sent it, so
                // a correction never retries a press that did not go out
                door.encoder_.intent_called_off();
            } else {
                door.encoder_.intend(0); // no move under way to correct
            }
        }
    }
    return removed;
}

template <typename Host>
void DryContactDoor<Host>::press_(DoorAction action)
{
    this->pressed_ = action;
    this->parent_()->flags_.wall_button_pending = false; // start a fresh debounce after our press
    this->parent_()->flags_.wall_button_held_over = true;
    this->write_outputs_(action, true);
    door_press_out(*this->parent_(), action);
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_MS, [this] {
        this->write_outputs_(this->pressed_, false);
        this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_RELEASE_MS, [this] {
            if (this->waiting_ == DoorAction::UNKNOWN) {
                this->line_free_(); // nothing to hold back
                return;
            }
            after_obstruction_read_<scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS>(
                *this->parent_(), this->waiting_, [](auto& door, DoorAction) { door.protocol_.line_free_(); });
        });
    });
}

template <typename Host>
void DryContactDoor<Host>::line_free_()
{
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

template <typename Host>
void DryContactDoor<Host>::write_outputs_(DoorAction action, bool level)
{
    if (action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr) {
        this->host_()->discrete_open_pin_->digital_write(level);
    }
    if (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr) {
        this->host_()->discrete_close_pin_->digital_write(level);
    }
    this->host_()->tx_pin_->digital_write(level); // Single button control
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_DOOR_IMPL
