#pragma once

// Definitions for DryContactDoor (dry_contact_door.h). dry_contact.cpp defines
// RATGDO_DRY_CONTACT_DOOR_IMPL and includes this once; the guard keeps it out of the main.cpp
// ESPHome generates, which includes every header in the component. The including file supplies TAG
// and the ESP_LOG macros. Host supplies limits_, door_state_, ratgdo_ (door_state, received(),
// door_command_removed(), set_timeout()), tx_pin_, discrete_open_pin_ and discrete_close_pin_ (digital_write()).

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "dry_contact_door.h"

#include <algorithm>

namespace esphome::ratgdo::dry_contact {

template <typename Host>
void DryContactDoor<Host>::set_open_limit(bool state)
{
    ESP_LOGD(TAG, "Set open_limit_reached to %d", state);
    this->host_()->limits_.last_open_limit = this->host_()->limits_.open_limit_reached;
    this->host_()->limits_.last_close_limit = false;
    this->host_()->limits_.open_limit_reached = state;
    this->drop_waiting_stop_(state);
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::set_close_limit(bool state)
{
    ESP_LOGD(TAG, "Set close_limit_reached to %d", state);
    this->host_()->limits_.last_close_limit = this->host_()->limits_.close_limit_reached;
    this->host_()->limits_.last_open_limit = false;
    this->host_()->limits_.close_limit_reached = state;
    this->drop_waiting_stop_(state);
    this->send_door_state();
}

template <typename Host>
void DryContactDoor<Host>::send_door_state()
{
    if (this->host_()->limits_.open_limit_reached) {
        this->host_()->door_state_ = DoorState::OPEN;
    } else if (this->host_()->limits_.close_limit_reached) {
        this->host_()->door_state_ = DoorState::CLOSED;
    } else if (this->host_()->limits_.last_close_limit) {
        this->host_()->door_state_ = DoorState::OPENING;
    } else if (this->host_()->limits_.last_open_limit) {
        this->host_()->door_state_ = DoorState::CLOSING;
    } else if (this->host_()->door_state_ != DoorState::UNKNOWN) {
        // Neither limit is reached and neither just changed (a sync rereads them): nothing new,
        // and the door may have stopped since the move this cached
        return;
    }

    this->parent_()->received(this->host_()->door_state_);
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
// A beam break reported while closing (on_obstructed()) holds, its checks starting no run toward
// learning a slower sensor, whatever the door does meanwhile (the opener's pause, its reversal, a
// close it makes on its own), until a check reads clear, the door reaches OPEN or CLOSED, or HOLD_MS
// pass. A sensor that slowed down during the close is learned at rest at the end, or once that
// bound is up.
template <typename Host>
bool DryContactDoor<Host>::beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake)
{
    if (this->held_) {
        const DoorState state = *this->parent_()->door_state;
        if (state == DoorState::OPEN || state == DoorState::CLOSED || this->held_ms_ >= HOLD_MS) {
            this->held_ = false;
        } else {
            this->held_ms_ = std::min<uint32_t>(this->held_ms_ + elapsed_ms, HOLD_MS);
        }
    }
    if (!awake || pulses == 0) {
        // A sleeping or fully blocked sensor is left to the zero-pulse check
        this->clear_low_run_();
        return false;
    }
    const bool closing = this->held_ || this->closing_();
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
        if (!low) {
            this->held_ = false; // the beam is clear
        } else {
            if (this->held_) {
                // A blockage that outlasts the reversal, or the opener's pause before it, is no
                // slower sensor (one is learned at rest): its checks start no run toward one
                this->clear_low_run_();
                this->low_history_ = 1;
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
        this->pulse_sum_ += pulses_per_check;
        if (++this->pulse_checks_ == PULSE_AVERAGE_CHECKS) {
            this->set_pulse_average_(this->pulse_sum_ / PULSE_AVERAGE_CHECKS);
        }
    }
    return false;
}

template <typename Host>
void DryContactDoor<Host>::on_obstructed()
{
    if (this->closing_()) {
        // A press waiting for the one before it to release would halt the reversal: it is called
        // off with the rest (opener_reversed()); the press that holds the line still releases
        this->parent_()->opener_reversed();
        this->held_ = true;
        this->held_ms_ = 0;
#ifndef RATGDO_USE_ENCODER
        // The limit switches only report the ends of travel: the reversal is reported here. An
        // encoder counts it
        this->host_()->door_state_ = DoorState::OPENING;
        this->parent_()->received(this->host_()->door_state_);
#endif
    }
}

template <typename Host>
void DryContactDoor<Host>::door_action(DoorAction action)
{
    // Encoder builds do not have physical limit switches
    // so `limits_` is never updated. Instead, we rely on the derived `door_state`
    // which correctly reflects the software-calibrated limits.
#ifdef RATGDO_USE_ENCODER
    auto current_state = *this->parent_()->door_state;
    if (action == DoorAction::OPEN && current_state == DoorState::OPEN) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && current_state == DoorState::CLOSED) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#else
    if (action == DoorAction::OPEN && this->host_()->limits_.open_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully open. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
    if (action == DoorAction::CLOSE && this->host_()->limits_.close_limit_reached) {
        ESP_LOGW(TAG, "The door is already fully closed. Ignoring door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
        return;
    }
#endif

    if (this->pressed_ != DoorAction::UNKNOWN) {
        // A press holds the line, or released it too recently for the opener to count another:
        // this one goes out after it, replacing any still waiting (the last press wins)
        ESP_LOGD(TAG, "Door action %s waits for the previous press to release", LOG_STR_ARG(DoorAction_to_string(action)));
        this->waiting_ = action;
        return;
    }

    ESP_LOG1(TAG, "Door action: %s", LOG_STR_ARG(DoorAction_to_string(action)));
    this->press_(action);
}

template <typename Host>
DoorAction DryContactDoor<Host>::cancel_queued_door_commands()
{
    const DoorAction removed = this->waiting_;
    if (removed != DoorAction::UNKNOWN) {
        this->waiting_ = DoorAction::UNKNOWN;
        this->parent_()->door_command_removed(removed);
    }
    return removed;
}

template <typename Host>
void DryContactDoor<Host>::press_(DoorAction action)
{
    this->pressed_ = action;
    this->write_outputs_(action, true);
    this->parent_()->door_press_out(action);
    this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_MS, [this] {
        this->write_outputs_(this->pressed_, false);
        this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, PRESS_RELEASE_MS, [this] {
            if (this->waiting_ != DoorAction::UNKNOWN && this->obstruction_read_due()) {
                // A beam break from just before now is still being read: the press waits for it,
                // so the opener's reversal can call it off (on_obstructed())
                this->parent_()->set_timeout(scheduler_ids::TIMEOUT_DRY_CONTACT_PRESS, OBSTRUCTION_READ_MS, [this] { this->line_free_(); });
                return;
            }
            this->line_free_();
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
