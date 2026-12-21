#pragma once
// Definitions of DoorControl (door_control.h). Compiled once, by ratgdo.cpp, which defines
// RATGDO_DOOR_CONTROL_IMPL and has TAG, the scheduler IDs and the logging macros in scope.
// ESPHome includes every component header in main.cpp, where none of these exist, so without the
// define this file is empty.
//
// Besides Host, the code uses these names from outside it, which a unit test has to supply:
// TAG, the scheduler_ids timeouts, ESP_LOG*, LOG_STR_ARG, DoorState_to_string, DoorAction_to_string,
// ObstructionState_to_string,
// millis(), clamp(), round(), DOOR_POSITION_UNKNOWN, DOOR_DELTA_UNKNOWN, DOOR_STATE_CALLBACK_TIMEOUT, MIN_POSITION_MOVE_MS
// and RATGDOEncoderSettings. Through Host it also calls ESPHome-shaped members:
// encoder_sensor_->publish_state(), encoder_pref_.save(), set_timeout(), cancel_timeout() and
// obstruction_state (Security+ 1.0: obstruction_opener_ms_ and two flags_ bits too).
//
// The build switches select the code as on the device: one of PROTOCOL_SECPLUSV2,
// PROTOCOL_SECPLUSV1 or PROTOCOL_DRYCONTACT, plus RATGDO_USE_ENCODER and RATGDO_USE_CLOSING_DELAY
// where used. ENC_DIRECTION_CORRECTION_ENABLED defaults from the protocol in door_control.h (on
// for dry contact), so define the protocol before including it.
#ifdef RATGDO_DOOR_CONTROL_IMPL

#include "door_control.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace esphome::ratgdo {

// Grace period for the opener to broadcast a state change after the encoder detects movement.
// If movement continues without an opener update beyond this threshold, it is attributed to manual operation.
static constexpr uint32_t PROTOCOL_STALE_MS = 500;

// Status read delay after an Open at OPEN or a Close at CLOSED (#298: answered CLOSING only)
static constexpr float AT_END_STATUS_READ_S = 2;
#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
// Long enough for the opener's answer to a query, or its own report, to land first
static constexpr uint32_t CONFIRM_STATE_MS = 3000;
#endif

#ifdef RATGDO_USE_ENCODER
// The door is declared stopped when no pulse arrives for twice the largest gap between pulses of
// this move, but at least ENC_STOPPED_WATCHDOG_MS and at most ENC_STOPPED_WATCHDOG_MAX_MS. Before
// the move has a gap of its own, the last real move's (one with ENC_MIN_MOVE_GAPS gaps, not a
// wobble) times it, or the maximum until one is known after boot, so a slow door (one step every
// 2 s or more) is not declared stopped between steps.
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MS = 2000;
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MAX_MS = 10000;
static constexpr uint8_t ENC_MIN_MOVE_GAPS = 3;

// Motion from rest is shown once it lasted PROTOCOL_STALE_MS and the count is this many steps from
// where the door sat: a door settling a step at an end, and back, has not moved
static constexpr int16_t ENC_MOTION_MIN_STEPS = 2;

static constexpr int8_t ENC_DIRECTION_CHANGE_THRESHOLD = 3; // Number of consecutive ISR pulses in the opposite direction
                                                            // required to confirm a real direction reversal mid-travel.
#endif

template <typename Host>
void DoorControl<Host>::received(const DoorState reported, bool from_opener)
{
#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
    this->host_()->cancel_timeout(TIMEOUT_DOOR_CONFIRM_STATE); // a report came first
#endif
    DoorState door_state = reported;
    if (from_opener) {
        this->press_answered_(reported); // a state from the encoder count is not the opener's answer
    }
#ifdef PROTOCOL_SECPLUSV2
    // An opener stopped at the closed limit before its motor started answers STOPPED there until
    // the next press: a door not seen leaving CLOSED is shown CLOSED
    if (from_opener) {
        ClosedMark mark = this->host_()->flags_.closed_mark;
        if (door_state == DoorState::CLOSED) {
            mark = ClosedMark::CLOSED_REPORTED;
        } else if (opening_or_open(door_state) || door_state == DoorState::CLOSING) {
            mark = ClosedMark::LEFT;
        } else if (door_state == DoorState::STOPPED && mark != ClosedMark::LEFT) {
            if (this->encoder_off_the_bottom_()) {
                mark = ClosedMark::LEFT;
            } else {
                ESP_LOGD(TAG, "Door never left CLOSED, showing its STOPPED as CLOSED");
                mark = ClosedMark::STOPPED_SHOWN_CLOSED;
                door_state = DoorState::CLOSED;
            }
        } else if (mark == ClosedMark::STOPPED_SHOWN_CLOSED) {
            mark = ClosedMark::CLOSED_REPORTED; // an UNKNOWN: the state shown is no longer the STOPPED
        }
        this->host_()->flags_.closed_mark = mark;
    }
#endif
#ifdef RATGDO_USE_ENCODER
    bool protocol_state_changed = false;
    if (this->host_()->protocol_door_state_ != door_state) {
        protocol_state_changed = true;
        this->host_()->protocol_door_state_ = door_state;
    }

    if (protocol_state_changed || door_state == DoorState::OPENING || door_state == DoorState::CLOSING || door_state == this->host_()->encoder_door_state_) {
        this->host_()->encoder_motion_onset_ms_ = 0; // Protocol caught up, clear any pending manual operation trip
        if (*this->host_()->manually_operated_state != ManuallyOperatedState::NO) {
            this->host_()->manually_operated_state = ManuallyOperatedState::NO;
        }
    } else {
        if (*this->host_()->manually_operated_state == ManuallyOperatedState::YES) {
            ESP_LOGW(TAG, "Dropping protocol state %s due to latched manual operation", LOG_STR_ARG(DoorState_to_string(door_state)));
            return;
        }
    }
#endif

    this->set_resolved_door_state(door_state);
}

#ifdef RATGDO_USE_ENCODER
template <typename Host>
void DoorControl<Host>::encoder_received(const DoorState door_state)
{
    this->host_()->encoder_door_state_ = door_state;

    auto proto_state = this->host_()->protocol_door_state_;

    if (proto_state == DoorState::UNKNOWN) {
#ifdef PROTOCOL_DRYCONTACT
        // The end a calibration finished at is what sync() derives at a calibrated boot, so a
        // step from it waits PROTOCOL_STALE_MS for more motion as it does after that boot
        if (at_rest_(door_state) && this->encoder_calibrated_()) {
            this->host_()->protocol_door_state_ = door_state;
        }
#endif
        this->set_resolved_door_state(door_state);
        return;
    }

    if ((door_state == DoorState::OPENING || door_state == DoorState::CLOSING) && at_rest_(proto_state)) {
        if (this->host_()->encoder_motion_onset_ms_ == 0) {
            this->host_()->encoder_motion_onset_ms_ = millis();
        } else if (millis() - this->host_()->encoder_motion_onset_ms_ > PROTOCOL_STALE_MS
            && (!at_rest_(*this->host_()->door_state)
                || std::abs(this->host_()->enc_last_ - this->host_()->enc_rest_count_) >= ENC_MOTION_MIN_STEPS)) {
            if (*this->host_()->manually_operated_state != ManuallyOperatedState::YES) {
                this->host_()->manually_operated_state = ManuallyOperatedState::YES;
            }
            this->set_resolved_door_state(door_state);
        }
    } else {
        this->host_()->encoder_motion_onset_ms_ = 0;
        if (at_rest_(door_state)) {
#ifdef PROTOCOL_DRYCONTACT
            // Dry contact encoder builds have no limit switches: the encoder is the only source
            constexpr bool encoder_owns_ends = true;
#else
            // Security+ reports its own end states; the encoder's only count once manual operation latched
            const bool encoder_owns_ends = *this->host_()->manually_operated_state == ManuallyOperatedState::YES;
#endif
            if (encoder_owns_ends) {
                this->set_resolved_door_state(door_state);
                this->confirm_inferred_end_(door_state);
            }
        }
    }
}
#endif

template <typename Host>
void DoorControl<Host>::set_resolved_door_state(const DoorState door_state)
{
    auto prev_door_state = *this->host_()->door_state;
    const bool at_rest = at_rest_(door_state);

    if (prev_door_state == door_state) {
        // An ignored command leaves the door where it was: what waits runs on the repeat, and the
        // motor is off at rest even when nothing shown changes
        if (at_rest) {
            this->host_()->motor_state = MotorState::OFF;
            this->door_at_rest_(door_state);
        }
        return;
    }

    ESP_LOGD(TAG, "Door state=%s", LOG_STR_ARG(DoorState_to_string(door_state)));
    const uint32_t now = millis();

#ifdef RATGDO_USE_ENCODER
    // Auto-calibration logic
#ifndef PROTOCOL_DRYCONTACT
    if (this->host_()->encoder_sensor_ != nullptr) {
        if (door_state == DoorState::OPENING || door_state == DoorState::CLOSING) {
            // Only a direction from this move counts: the stopped watchdog can wait longer than the
            // pause before the next move, so the last move's direction may still be latched, and the
            // first steps of a reversal do not flip the latch yet
            if (this->host_()->enc_travel_dir_ != 0 && this->host_()->enc_last_dir_ == this->host_()->enc_travel_dir_
                && now - this->host_()->enc_last_step_ms_ <= ENC_STOPPED_WATCHDOG_MS) {
                bool enc_is_opening = (this->host_()->enc_travel_dir_ > 0) ? !this->host_()->flags_.reverse_encoder : this->host_()->flags_.reverse_encoder;
                bool proto_is_opening = (door_state == DoorState::OPENING);
                if (enc_is_opening != proto_is_opening) {
                    this->host_()->flags_.reverse_encoder = !this->host_()->flags_.reverse_encoder;
                    ESP_LOGI(TAG, "Auto-calibrated encoder direction: reverse_encoder=%d", this->host_()->flags_.reverse_encoder);

                    if (this->host_()->encoder_door_state_ == DoorState::OPENING)
                        this->host_()->encoder_door_state_ = DoorState::CLOSING;
                    else if (this->host_()->encoder_door_state_ == DoorState::CLOSING)
                        this->host_()->encoder_door_state_ = DoorState::OPENING;
                }
#ifdef PROTOCOL_SECPLUSV2
                // Saved with the calibration, so the next boot knows which end is closed
                if (enc_is_opening != proto_is_opening || !this->host_()->flags_.enc_dir_known) {
                    this->host_()->flags_.enc_dir_known = true;
                    this->encoder_save_();
                }
#endif
            }
        }
    }
#endif // PROTOCOL_DRYCONTACT
#endif

#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    // The encoder reports an end when its stopped watchdog fires; the door got there at its last step
    const uint32_t arrived_ms = this->host_()->encoder_sensor_ != nullptr ? this->host_()->enc_last_step_ms_ : now;
    // and started at its first step, half a second before the motion is reported
    const uint32_t started_ms = this->host_()->encoder_motion_onset_ms_ != 0 ? this->host_()->encoder_motion_onset_ms_ : now;
#else
    const uint32_t arrived_ms = now;
    const uint32_t started_ms = now;
#endif
    // The direction this state moves in or ended; STOPPED and UNKNOWN match none of these states
    const bool opens = opening_or_open(door_state);
    const DoorState moving = opens ? DoorState::OPENING : DoorState::CLOSING;
    const DoorState from_end = opens ? DoorState::CLOSED : DoorState::OPEN;
    const DoorState to_end = opens ? DoorState::OPEN : DoorState::CLOSED;
    const float duration = opens ? *this->host_()->opening_duration : *this->host_()->closing_duration;
    const bool duration_known = duration != 0;

    // Duration calibration: a full move from one end to the other, with no stop on the way
    if (door_state == DoorState::STOPPED) {
        if (*this->host_()->opening_duration == 0) {
            this->host_()->start_opening = -1;
        }
        if (*this->host_()->closing_duration == 0) {
            this->host_()->start_closing = -1;
        }
    } else if (!duration_known) {
        float& start = opens ? this->host_()->start_opening : this->host_()->start_closing;
        if (door_state == moving && prev_door_state == from_end) {
            start = started_ms;
        } else if (door_state == to_end && prev_door_state == moving && start > 0) {
            auto elapsed = (arrived_ms - start) / 1000;
            const float learned = round(elapsed * 10) / 10;
            if (opens) {
                this->host_()->set_opening_duration(learned);
            } else {
                this->host_()->set_closing_duration(learned);
            }
        }
    }

    if (door_state == moving) {
        // Straight from the other direction is a reversal: rebase from the position reached
        const DoorState reversed_from = opens ? DoorState::CLOSING : DoorState::OPENING;
        if (prev_door_state == reversed_from) {
            this->freeze_estimate_();
            this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
        }
        this->host_()->door_start_moving = now;
        this->host_()->door_start_position = *this->host_()->door_position;
        if (this->host_()->door_move_delta == DOOR_DELTA_UNKNOWN) {
            this->host_()->door_move_delta = (opens ? 1.0f : 0.0f) - this->host_()->door_start_position;
        }
        if (duration_known) {
#ifdef RATGDO_USE_ENCODER
            if (this->host_()->encoder_sensor_ == nullptr)
#endif
                this->host_()->schedule_door_position_sync();
            // A move started from the wall or a remote has no command to arm this (#699); a
            // reversal keeps the query its move armed.
            // #298: a close from CLOSED keeps the read its CLOSE armed
            if (prev_door_state != reversed_from
                && (opens || prev_door_state != DoorState::CLOSED || !this->host_()->flags_.status_read_armed)) {
                this->query_status_unless_at_(to_end, duration);
            }
        }
    } else if (at_rest) {
        if (door_state == DoorState::STOPPED) {
#ifdef RATGDO_USE_ENCODER
            if (this->host_()->encoder_sensor_ == nullptr)
#endif
                this->host_()->door_position_update();
            if (*this->host_()->door_position == DOOR_POSITION_UNKNOWN) {
                this->host_()->door_position = 0.5; // best guess
            }
        } else {
            this->host_()->door_position = opens ? 1.0f : 0.0f;
        }
        this->host_()->cancel_position_sync_callbacks();
        if (door_state == DoorState::STOPPED) {
            this->cancel_status_read_();
        }
#ifdef RATGDO_USE_ENCODER
        this->host_()->enc_intended_dir_ = 0; // intent satisfied, or expired when the door stopped
#endif
        this->host_()->motor_state = MotorState::OFF;
    }

    if (door_state == DoorState::CLOSED && door_state != prev_door_state) {
        this->host_()->query_openings();
    }

    this->host_()->door_state = door_state;

    // A STOP stays pending while the door moves: Security+ 1.0 answers a STOP while closing by
    // reversing first, and only its second toggle stops the door. The expiry ends the wait
    if (at_rest) {
        this->door_at_rest_(door_state);
    }
}

template <typename Host>
void DoorControl<Host>::set_pending_(DoorPending pending)
{
    if (pending == DoorPending::STOP && this->host_()->door_pending_ == DoorPending::STOP) {
        return; // a repeated Stop keeps the first one's expiry, so a door restarted from the wall can be stopped again
    }
    this->host_()->door_pending_ = pending;
    if (pending != DoorPending::STOP) {
        // A queued command replaces a move to a position: its timer would stop the door again
        this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    }
#ifndef PROTOCOL_SECPLUSV2
    this->arm_pending_expiry_(); // Security+ 2.0 arms it when the STOP goes out
#endif
}

// The wait for the STOP's answer: when it ends, what waits runs if the door is at rest
template <typename Host>
void DoorControl<Host>::arm_pending_expiry_()
{
#ifdef PROTOCOL_SECPLUSV2
    uint32_t expiry_ms = STOP_ANSWER_WAIT_MS;
#else
    uint32_t expiry_ms = DOOR_STATE_CALLBACK_TIMEOUT;
#endif
#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    if (this->host_()->encoder_sensor_ != nullptr) {
        if (this->host_()->door_pending_ != DoorPending::STOP && this->host_()->enc_travel_dir_ != 0) {
            // The stopped watchdog always ends a move, however long the door coasts. With no move
            // under way (the opener ignored the command) nothing will fire it: keep the expiry
            this->host_()->cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
            return;
        }
        // Not re-armed by later steps: a door restarted from the wall can be stopped again
        expiry_ms += this->encoder_stopped_ms_();
    }
#endif
    this->host_()->set_timeout(TIMEOUT_DOOR_PENDING_EXPIRY, expiry_ms, [this]() {
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
        // Limit switches report no stop mid-travel, so the wait always ends here: the STOP pulse
        // has settled, and the door is at rest. That runs what waited behind the STOP
        const DoorState moving = *this->host_()->door_state;
        if (moving == DoorState::OPENING || moving == DoorState::CLOSING) {
            ESP_LOGD(TAG, "No stop report on this board; the door stopped");
            this->host_()->stopped_from_ = moving;
            this->set_resolved_door_state(DoorState::STOPPED);
        } else {
            this->door_at_rest_(moving);
        }
#else
#ifdef PROTOCOL_SECPLUSV2
        // Past the STOP's answer window: a report at rest from before it now counts
        const DoorState state = *this->host_()->door_state;
        if (at_rest_(state)) {
            if (this->press_unanswered_()) {
                // A later press superseded it; left pending, nothing would time it
                ESP_LOGD(TAG, "A press went out after the STOP, dropping the pending command");
                this->clear_pending_();
            } else {
                this->door_at_rest_(state);
            }
            return;
        }
#endif
        if (this->host_()->door_pending_ == DoorPending::STOP) {
            ESP_LOGD(TAG, "No stop report yet; nothing waits behind the STOP"); // a slow coast, or a missed report
        } else {
            ESP_LOGW(TAG, "The door did not answer the STOP, dropping the pending command");
        }
        this->host_()->door_pending_ = DoorPending::NONE;
#endif
    });
}

template <typename Host>
void DoorControl<Host>::clear_pending_()
{
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        this->host_()->door_pending_ = DoorPending::NONE;
        this->host_()->cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
        this->host_()->cancel_timeout(TIMEOUT_DIR_CORRECTION);
#endif
    }
}

// Send a STOP unless one is already on its way, then wait for the door to come to rest
template <typename Host>
void DoorControl<Host>::stop_then_(DoorPending next)
{
#ifdef RATGDO_USE_ENCODER
    // The move this STOP ends no longer has a direction to correct: a wall button may restart the
    // door either way. What waits behind the STOP sets its own when it is sent
    this->host_()->enc_intended_dir_ = 0;
#endif
    if (this->host_()->door_pending_ == DoorPending::NONE) {
        [[maybe_unused]] const DoorState before = *this->host_()->door_state;
        this->door_action(DoorAction::STOP); // on dry contact without an encoder, door_press_out() records it
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
        if (*this->host_()->door_state != before) {
            // The press went out at once and reversed the door: nothing comes to rest for a
            // command to wait behind (door_press_out() drops one waiting behind a STOP sent later)
            if (next == DoorPending::POSITION) {
                this->warn_press_reverses_move_(this->host_()->door_pending_position_);
            }
            return;
        }
#endif
    }
    this->set_pending_(next);
}

#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
// An Open or Close while the wrong-direction correction waits to stop the door going the way it
// asks: the last press wins, so the correction is dropped before its STOP goes out, with its retry
// or a Stop pressed since, which counted on that STOP. `cancelled` is what the press called off
// unsent (supersede_unsent_())
template <typename Host>
bool DoorControl<Host>::correction_goes_way_(DoorPending next, DoorAction cancelled)
{
    // The way the door goes, as the correction saw it: the reported state may still read STOPPED
    const int8_t dir = this->host_()->enc_travel_dir_ != 0 ? this->host_()->enc_travel_dir_ : this->host_()->enc_last_dir_;
    const bool opening = (dir > 0) != this->host_()->flags_.reverse_encoder;
    if (opening != (next == DoorPending::OPEN)) {
        return false;
    }
    // The correction's STOP is still to go out: its timer armed, or the STOP queued behind a press
    // and just called off (`cancelled`), which took the retry, or a Stop pressed since, with it. A
    // STOP that went out is not called off, and what waits behind it stays: another press called
    // off then is not the STOP
    if (!this->host_()->cancel_timeout(TIMEOUT_DIR_CORRECTION) && cancelled != DoorAction::STOP) {
        return false;
    }
    this->clear_pending_();
    return true;
}
#endif

// Open while opening, or Close while closing: wait behind a STOP on its way, or else let a move
// to a position run to the end
template <typename Host>
void DoorControl<Host>::keep_moving_(DoorPending next)
{
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        this->set_pending_(next); // behind a STOP on its way, whose second toggle is still to go
    } else {
        // Already moving as asked: a queued Security+ 1.0 toggle would turn it
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
        // The last press wins: the way it asked is the way to correct to, whatever an earlier
        // press called off left behind
        this->host_()->enc_intended_dir_ = next == DoorPending::OPEN ? 1 : -1;
#ifdef PROTOCOL_DRYCONTACT
        // and the way a waiting press called off later goes back to (door_command_removed())
        this->host_()->flags_.enc_sent_dir = this->host_()->enc_intended_dir_;
#endif
#endif
        this->sends_nothing_();
    }
}

// The door came to rest: run what was waiting for the STOP
template <typename Host>
void DoorControl<Host>::door_at_rest_(DoorState door_state)
{
    if (this->host_()->door_pending_ != DoorPending::NONE && this->press_unanswered_()) {
        // A report from before the press: what waits runs on its answer or at the STOP's expiry
        ESP_LOGV(TAG, "Report predates the press");
        return;
    }
    const DoorPending pending = this->host_()->door_pending_;
    this->clear_pending_();
    switch (pending) {
    case DoorPending::OPEN:
    case DoorPending::RETRY_OPEN:
    case DoorPending::CLOSE:
    case DoorPending::RETRY_CLOSE: {
        const bool open = pending == DoorPending::OPEN || pending == DoorPending::RETRY_OPEN;
        const DoorAction action = open ? DoorAction::OPEN : DoorAction::CLOSE;
        if (door_state != (open ? DoorState::OPEN : DoorState::CLOSED)) {
            ESP_LOGD(TAG, "Door stopped, sending %s", LOG_STR_ARG(DoorAction_to_string(action)));
            if (pending == DoorPending::OPEN) {
                this->door_open();
            } else if (pending == DoorPending::CLOSE) {
                this->door_close(); // with its TOGGLE fallback and direction tracking
            } else {
                this->door_action(action); // the retry is sent once, with no direction to correct
            }
        }
        break;
    }
    case DoorPending::CLOSE_AFTER_STOP:
        if (door_state == DoorState::OPEN) {
            ESP_LOGD(TAG, "Door opened instead of stopping, sending CLOSE");
            this->door_close();
        } else if (door_state == DoorState::STOPPED) {
            ESP_LOGD(TAG, "Door stopped, sending CLOSE");
#ifdef RATGDO_USE_ENCODER
            this->host_()->enc_intended_dir_ = -1;
#endif
#if defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
            this->door_action(DoorAction::CLOSE); // the same button pulse as a toggle
#else
            // As a Close from STOPPED: openers without obstruction sensors ignore CLOSE, so TOGGLE,
            // and on limit-switch boards the one button unless a close output is fitted
            this->send_close_();
#endif
        }
        break;
    case DoorPending::POSITION:
        this->door_move_to_position(this->host_()->door_pending_position_);
        break;
    default:
        break;
    }
}

// The last press wins: calls off the unsent door command, held back by the closing delay or queued.
// Returns the queued press called off, else HELD_BACK_CALLED_OFF for a close or toggle the delay
// held back, else UNKNOWN
template <typename Host>
DoorAction DoorControl<Host>::supersede_unsent_()
{
    this->cancel_rerun_();
    const bool delayed = this->cancel_delayed_action_();
    const DoorAction queued = this->host_()->protocol_.cancel_queued_door_commands();
    return queued == DoorAction::UNKNOWN && delayed ? HELD_BACK_CALLED_OFF : queued;
}

#ifdef RATGDO_USE_CLOSING_DELAY
// A Stop, Open, Toggle or position move during the closing delay calls off the close or toggle
// the delay holds back; true when there was one
template <typename Host>
bool DoorControl<Host>::cancel_delayed_action_()
{
    if (*this->host_()->door_action_delayed != DoorActionDelayed::YES) {
        return false;
    }
    ESP_LOGD(TAG, "Delayed action cancelled");
    this->host_()->cancel_timeout(TIMEOUT_DOOR_ACTION);
    this->host_()->door_action_delayed = DoorActionDelayed::NO;
    this->host_()->flags_.move_to_position = false; // its timers start when it goes out
#ifdef RATGDO_USE_ENCODER
    if (!this->moving_(*this->host_()->door_state) && this->host_()->door_pending_ == DoorPending::NONE) {
        // The held-back close was the whole move: its direction goes with it
        this->host_()->enc_intended_dir_ = 0;
    }
#endif
    return true;
}
#endif

#ifdef PROTOCOL_DRYCONTACT
template <typename Host>
void DoorControl<Host>::opener_reversed()
{
    this->clear_pending_();
    this->supersede_unsent_();
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#ifdef RATGDO_USE_ENCODER
    this->host_()->enc_intended_dir_ = 0;
#endif
}
#endif

template <typename Host>
void DoorControl<Host>::door_open()
{
    // then open as asked: at OPEN that sends nothing more
    [[maybe_unused]] const DoorAction cancelled = this->supersede_unsent_();
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
    if (this->correction_goes_way_(DoorPending::OPEN, cancelled)) {
        this->keep_moving_(DoorPending::OPEN);
        return;
    }
#endif
    if (this->effective_state_() == DoorState::OPENING || this->host_()->door_pending_ != DoorPending::NONE) {
        // Ignored by the opener while opening; behind a STOP on its way a pulse now could restart
        // the door, so open once it is at rest
        this->keep_moving_(DoorPending::OPEN);
        return;
    }

#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response;
    // not when the door is already open and nothing will move
    if (*this->host_()->door_state != DoorState::OPEN) {
        this->host_()->enc_intended_dir_ = 1;
    }
#endif
    // The Open replaces a move to a position: its timer would send a STOP into the new move
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
    if (this->start_multi_press_(DoorAction::OPEN, DoorAction::OPEN)) {
        return;
    }
#endif
    this->door_action(DoorAction::OPEN);
}

#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
// Where a pulse sends the door: OPEN or CLOSE with an output of its own goes that way; otherwise it
// is a press of the single button. A door stopped mid-travel reverses its last move, an opening
// door stops, and a closing door reverses with Stop reverses while closing on and stops otherwise
// (start_multi_press_() plans no press made while closing until the setting says which)
template <typename Host>
DoorState DoorControl<Host>::state_after_press_(DoorAction action)
{
    if (this->host_()->protocol_.has_output_for(action)) {
        return action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    }
    switch (*this->host_()->door_state) {
    case DoorState::OPENING:
        return DoorState::STOPPED;
    case DoorState::CLOSING:
        return this->host_()->flags_.stop_reverses_while_closing ? DoorState::OPENING : DoorState::STOPPED;
    default:
        return this->host_()->stopped_from_ == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
    }
}

// Whether the pulse for an Open (OPEN) or a Close (CLOSE or the TOGGLE fallback) sends a door
// stopped mid-travel the other way: one button press reverses its last move
template <typename Host>
bool DoorControl<Host>::press_reverses_(DoorAction action)
{
    const DoorState wanted = action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    return *this->host_()->door_state == DoorState::STOPPED && this->state_after_press_(action) != wanted;
}

// An Open or a Close sends as many presses as state_after_press_() needs: when one press does not
// send the door the way asked, the press still goes out and the command runs again once the door
// has answered it. A press that stops the door is answered once the door is at rest (a STOP with
// the command pending, as a Close while opening already is); a press that reverses its last move,
// once it moves. True when the command took more than one press
template <typename Host>
bool DoorControl<Host>::start_multi_press_(DoorAction command, DoorAction press)
{
    const DoorState state = *this->host_()->door_state;
    if (state != DoorState::STOPPED && !this->moving_(state)) {
        return false; // at a limit, or not known yet: one press
    }
    const DoorState after = this->state_after_press_(press);
    if (after == (command == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING)) {
        return false; // one press does it
    }
    if (!this->host_()->flags_.stop_reverses_while_closing && (state == DoorState::CLOSING || after == DoorState::CLOSING)) {
        // The plan needs a press while closing, which stops some openers and reverses others: one
        // press until the setting says which (issue #775)
        if (this->press_reverses_(press)) {
            ESP_LOGW(TAG, "One button press reverses the stopped door's last move: it goes the other way");
        }
        return false;
    }
    if (after == DoorState::STOPPED) {
        this->stop_then_(command == DoorAction::OPEN ? DoorPending::OPEN : DoorPending::CLOSE_AFTER_STOP);
        return true;
    }
    ESP_LOGD(TAG, "One press reverses the door's last move; %s again once it moves", LOG_STR_ARG(DoorAction_to_string(command)));
    this->send_action_(press);
    // A second press before the button is released reaches the opener as the same press: the
    // command runs again once the press's release has run (due at the same time, queued before
    // this) and the output has been low PRESS_RELEASE_MS, however late the loop gets to it
    this->host_()->set_timeout(TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_MS, [this, command]() {
        this->host_()->set_timeout(TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_RELEASE_MS, [this, command]() {
            if (this->host_()->protocol_.obstruction_read_due()) {
                // A beam break from just before now is still being read: the command waits for it,
                // so the opener's reversal can call it off (opener_reversed())
                this->host_()->set_timeout(TIMEOUT_COMMAND_RERUN, dry_contact::OBSTRUCTION_READ_MS, [this, command]() { this->run_again_(command); });
                return;
            }
            this->run_again_(command);
        });
    });
    return true;
}

template <typename Host>
void DoorControl<Host>::run_again_(DoorAction command)
{
    if (command == DoorAction::OPEN) {
        this->door_open();
    } else {
        this->door_close();
    }
}

// Every command calls off an Open or Close waiting to run again
template <typename Host>
void DoorControl<Host>::cancel_rerun_()
{
    this->host_()->cancel_timeout(TIMEOUT_COMMAND_RERUN);
}

template <typename Host>
void DoorControl<Host>::warn_press_reverses_move_(float position)
{
    ESP_LOGW(TAG, "A press would move the door the other way; not moving to position %.2f", position);
}
#endif

template <typename Host>
DoorAction DoorControl<Host>::close_action_()
{
    // ROW openers without obstruction sensors ignore explicit CLOSE commands.
    // As a compromise, when STOPPED we fallback to TOGGLE. The GDO will typically
    // reverse its last direction, so we cannot guarantee it will actually
    // close instead of opening, but it is better than silently failing.
#ifdef PROTOCOL_DRYCONTACT
    // A fitted close output closes the door whatever it did last
    if (this->host_()->protocol_.has_output_for(DoorAction::CLOSE)) {
        return DoorAction::CLOSE;
    }
#endif
    return this->host_()->flags_.obstruction_sensor_detected ? DoorAction::CLOSE : DoorAction::TOGGLE;
}

template <typename Host>
void DoorControl<Host>::door_close()
{
    [[maybe_unused]] const DoorAction cancelled = this->supersede_unsent_();
    const DoorState state = this->effective_state_();
#if defined(RATGDO_USE_ENCODER) && ENC_DIRECTION_CORRECTION_ENABLED
    if (this->correction_goes_way_(DoorPending::CLOSE, cancelled)) {
        this->keep_moving_(DoorPending::CLOSE);
        return;
    }
#endif
    if (state == DoorState::CLOSING) {
        this->keep_moving_(DoorPending::CLOSE);
        return;
    }

    if (this->moving_(state)) {
        // have to stop door first, otherwise close command is ignored
        this->stop_then_(DoorPending::CLOSE_AFTER_STOP);
        return;
    }
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        // A STOP is on its way while the door still reads at rest (a correction caught early)
        this->set_pending_(DoorPending::CLOSE);
        return;
    }

    const DoorAction close_action = this->close_action_();
    const bool use_toggle = close_action == DoorAction::TOGGLE;
    if (!use_toggle || *this->host_()->door_state == DoorState::OPEN || *this->host_()->door_state == DoorState::STOPPED) {
        if (use_toggle) {
            ESP_LOGD(TAG, "No obstruction sensors detected. Close using TOGGLE.");
        }
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
        if (this->start_multi_press_(DoorAction::CLOSE, close_action)) {
            return;
        }
#endif
#ifdef RATGDO_USE_ENCODER
        // Record intended direction so on_encoder_update can detect a wrong-way GDO response;
        // not when the door is already closed and nothing will move
        if (*this->host_()->door_state != DoorState::CLOSED) {
            this->host_()->enc_intended_dir_ = -1;
        }
#endif
        this->send_close_();
    }
}

// Security+ 2.0 picks a Close's TOGGLE fallback as it goes out (door_press_due())
template <typename Host>
void DoorControl<Host>::send_close_()
{
#ifdef PROTOCOL_SECPLUSV2
    this->door_action(DoorAction::CLOSE);
#else
    this->door_action(this->close_action_());
#endif
}

#ifdef PROTOCOL_SECPLUSV2
template <typename Host>
DoorAction DoorControl<Host>::door_press_due(DoorAction action)
{
    if (action != DoorAction::CLOSE) {
        return action;
    }
    // A move to a position sends a plain CLOSE, as it always has
    const bool toggle = this->close_action_() != DoorAction::CLOSE && !this->host_()->flags_.move_to_position;
    const DoorState state = *this->host_()->door_state;
    // Not at a STOPPED shown as CLOSED, where the opener opens on a CLOSE; nor a TOGGLE for a door
    // closed or closing, which would open or stop it
    if (this->host_()->flags_.closed_mark == ClosedMark::STOPPED_SHOWN_CLOSED
        || (toggle && closing_or_closed(state))) {
        ESP_LOGD(TAG, "Door closed or closing, not sending the Close");
        return DoorAction::UNKNOWN;
    }
    return toggle ? DoorAction::TOGGLE : DoorAction::CLOSE;
}
#endif

#if defined(PROTOCOL_SECPLUSV2) && defined(RATGDO_USE_ENCODER)
template <typename Host>
void DoorControl<Host>::confirm_inferred_end_(DoorState state)
{
    if (state == DoorState::OPEN || state == DoorState::CLOSED) {
        this->host_()->set_timeout(TIMEOUT_DOOR_CONFIRM_STATE, CONFIRM_STATE_MS, [this] { this->host_()->query_status(); });
    }
}
#endif

template <typename Host>
void DoorControl<Host>::cancel_status_read_()
{
    this->host_()->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
    this->host_()->flags_.status_read_armed = false;
}

// Query the status 2 s after the door should have reached `end`, in case its report was lost
template <typename Host>
void DoorControl<Host>::query_status_unless_at_(DoorState end, float after_s)
{
    this->host_()->flags_.status_read_armed = true;
    this->host_()->set_timeout(TIMEOUT_DOOR_QUERY_STATE, (after_s + 2) * 1000, [this, end]() {
        this->host_()->flags_.status_read_armed = false;
        if (*this->host_()->door_state != end) {
            this->host_()->query_status();
        }
    });
}

template <typename Host>
void DoorControl<Host>::door_stop()
{
    const bool cancelled = this->supersede_unsent_() != DoorAction::UNKNOWN;
    // A STOP on its way means the door moves, even while its state still reads at rest (a
    // correction caught early): the Stop then replaces what waited behind it. On a limit-switch
    // board a door that settled to STOPPED gets no second pulse, which would restart it; a door
    // restarted from the wall is not seen, and a Toggle stops it
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        // Drop what was queued behind the STOP on its way, and do not send a second pulse
        ESP_LOGD(TAG, "Stop already sent, waiting for the door to stop");
    } else if (!this->moving_(this->effective_state_()) && *this->host_()->motor_state != MotorState::ON) {
        // At rest, unless an unanswered Toggle or a running motor may be moving it
        if (!cancelled) {
            ESP_LOGW(TAG, "The door is not moving.");
        }
        this->sends_nothing_();
        return; // the Stop only calls off what was unsent
    }
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION); // its STOP would restart the door
    this->stop_then_(DoorPending::STOP);
}

#if defined(PROTOCOL_SECPLUSV2) || defined(PROTOCOL_DRYCONTACT)
template <typename Host>
void DoorControl<Host>::door_command_removed(DoorAction removed)
{
    this->host_()->flags_.move_to_position = false;
    if (removed == DoorAction::STOP) {
        // A STOP that never goes out is never answered: what waits behind it goes with it. Any
        // other press records nothing until it goes out, so a STOP sent before it still counts
        this->clear_pending_();
#ifdef RATGDO_USE_ENCODER
        // Nor does it stop a move to a position: the end the door reaches is a real one
        this->host_()->flags_.enc_position_stop_pending = false;
#endif
    }
#ifdef RATGDO_USE_ENCODER
    if (!this->moving_(*this->host_()->door_state)) {
        this->host_()->enc_intended_dir_ = 0; // no move under way to correct
    }
#ifdef PROTOCOL_DRYCONTACT
    else {
        // (Any pending action went with clear_pending_() above.) The press called off set its own
        // direction: the door goes the way the last press sent it, so a correction never retries a
        // press that did not go out
        this->host_()->enc_intended_dir_ = this->host_()->flags_.enc_sent_dir;
    }
#endif
#endif
}
#endif

#ifdef PROTOCOL_DRYCONTACT
template <typename Host>
void DoorControl<Host>::door_press_out(DoorAction action)
{
#ifdef RATGDO_USE_ENCODER
    // A press while the door moves with no output of its own is a press of the single button,
    // which stops the opener (or reverses it, on some): what comes next waits for it to settle
    if (action != DoorAction::STOP && this->host_()->door_pending_ == DoorPending::NONE && this->moving_(*this->host_()->door_state)
        && !this->host_()->protocol_.has_output_for(action)) {
        this->set_pending_(DoorPending::STOP); // the encoder sees where it goes
        // The press stops the door rather than moving it the named way: its coast is not a wrong way
        this->host_()->enc_intended_dir_ = 0;
    }
    this->host_()->flags_.enc_sent_dir = this->host_()->enc_intended_dir_;
#else
    // Nothing reports what the press does: record it as it goes out
    const DoorState state = *this->host_()->door_state;
    if ((action != DoorAction::STOP && state == DoorState::STOPPED) || this->moving_(state)) {
        const DoorState after = this->state_after_press_(action);
        if (after != DoorState::STOPPED) {
            // A pulse from a stop mid-travel starts the door again, an output of its own drives it
            // the way it names, and on some openers a press while closing reverses it: record where
            // it goes. That also starts the position estimate
            if (action == DoorAction::STOP) {
                // A STOP that reverses the door: nothing comes to rest for a command to wait behind.
                // Dropped first, so a command sent as the state is published sets its own
                if (this->host_()->door_pending_ == DoorPending::POSITION) {
                    this->warn_press_reverses_move_(this->host_()->door_pending_position_);
                }
                this->clear_pending_();
            }
            this->set_resolved_door_state(after);
        } else {
            // The press stops the moving door: freeze the estimate where it stops, so a move
            // queued behind it is timed from there; a press other than a STOP waits for rest as a
            // STOP would
            this->freeze_estimate_();
            if (action != DoorAction::STOP && this->host_()->door_pending_ == DoorPending::NONE) {
                this->set_pending_(DoorPending::STOP);
            }
        }
    }
#endif
    this->door_sent_(action);
}
#endif

// A door command went out: its timers start now, after any closing delay or busy line
template <typename Host>
void DoorControl<Host>::door_sent_(DoorAction action)
{
#ifdef RATGDO_USE_ENCODER
    // Marked when the press goes out, after any closing delay, busy line or press before it
    this->mark_stop_commanded_(action);
#endif
    if (this->host_()->flags_.move_to_position) {
        this->host_()->flags_.move_to_position = false;
        const float delta = this->host_()->door_pending_position_ - *this->host_()->door_position;
        this->host_()->door_move_delta = delta;
        this->host_()->set_timeout(TIMEOUT_MOVE_TO_POSITION, this->move_ms_(delta), [this] {
#ifdef RATGDO_USE_ENCODER
            this->host_()->flags_.enc_position_stop_pending = true;
#endif
            this->stop_then_(DoorPending::STOP);
        });
        return;
    }
    const bool opens = action == DoorAction::OPEN;
    if (!opens && action != DoorAction::CLOSE) {
        return;
    }
    const DoorState end = opens ? DoorState::OPEN : DoorState::CLOSED;
    // With no duration learned there is no deadline: a long first move is not cut short (#194)
    const float after_s = *this->host_()->door_state == end ? AT_END_STATUS_READ_S
                                                            : (opens ? *this->host_()->opening_duration : *this->host_()->closing_duration);
    if (after_s > 0) {
        this->query_status_unless_at_(end, after_s);
    }
}

template <typename Host>
void DoorControl<Host>::door_toggle()
{
    // A second press calls the first off; at CLOSED a held-back Toggle opens the door
    // As supersede_unsent_(), spelled out: a Toggle needs the queued press and the held-back one
    // apart, to tell a second Toggle from a first press after a Close
    this->cancel_rerun_();
    const bool delayed = this->cancel_delayed_action_();
    if (this->host_()->protocol_.cancel_queued_door_commands() == DoorAction::TOGGLE
        || (delayed && *this->host_()->door_state != DoorState::CLOSED)) {
        return;
    }
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
    // A STOP pulse has gone out and the door is stopping: the toggle is a press on a stopped
    // door, which reverses its last move
    const DoorState moving = *this->host_()->door_state;
    const bool settling = this->host_()->door_pending_ != DoorPending::NONE
        && (moving == DoorState::OPENING || moving == DoorState::CLOSING);
    this->clear_pending_();
    if (settling) {
        this->host_()->stopped_from_ = moving;
        this->set_resolved_door_state(DoorState::STOPPED);
    }
#else
#ifdef PROTOCOL_DRYCONTACT
    // A STOP pending here went out (one unsent was called off above): the door still comes to
    // rest, and a later press called off this Toggle waits for that
    if (this->host_()->door_pending_ != DoorPending::STOP)
#endif
        this->clear_pending_();
#endif
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#ifdef RATGDO_USE_ENCODER
    this->host_()->enc_intended_dir_ = 0; // the opener picks the direction of a toggle
#endif
    this->door_action(DoorAction::TOGGLE);
}

template <typename Host>
void DoorControl<Host>::door_action(DoorAction action)
{
#ifdef RATGDO_USE_CLOSING_DELAY
    if (*this->host_()->closing_delay > 0 && (action == DoorAction::CLOSE || (action == DoorAction::TOGGLE && *this->host_()->door_state != DoorState::CLOSED))) {
        this->host_()->door_action_delayed = DoorActionDelayed::YES;
        this->host_()->set_timeout(TIMEOUT_DOOR_ACTION, *this->host_()->closing_delay * 1000, [this, action] {
            this->host_()->door_action_delayed = DoorActionDelayed::NO;
            this->send_action_(action);
        });
        return;
    }
#endif
    this->send_action_(action);
}

template <typename Host>
void DoorControl<Host>::send_action_(DoorAction action)
{
    this->host_()->protocol_.door_action(action); // dry contact records it in door_press_out()
#ifdef PROTOCOL_SECPLUSV1
    this->door_sent_(action); // Security+ 2.0 calls door_press_sent(), dry contact door_press_out()
#endif
}

#ifdef RATGDO_USE_ENCODER
// A STOP, or any pulse while the door moves, can stop it mid-travel: not an end to learn
template <typename Host>
void DoorControl<Host>::mark_stop_commanded_(DoorAction action)
{
    const uint32_t now = millis();
    const DoorState state = *this->host_()->door_state;
    const bool moving = state == DoorState::OPENING || state == DoorState::CLOSING
        || (this->host_()->enc_travel_dir_ != 0 && now - this->host_()->enc_last_step_ms_ < ENC_STOPPED_WATCHDOG_MS);
    if (action == DoorAction::STOP || moving) {
        this->host_()->enc_stop_commanded_ms_ = std::max<uint32_t>(now, 1);
    }
}
#endif

// The door state, or the direction of a press not yet answered: a Stop right after an Open stops it
template <typename Host>
DoorState DoorControl<Host>::effective_state_()
{
#ifdef PROTOCOL_SECPLUSV2
    // The newest press unanswered goes ahead of a report from before it, a move included
    if (this->press_unanswered_()) {
        return this->host_()->door_press_.direction;
    }
#endif
    return *this->host_()->door_state;
}

#ifdef PROTOCOL_SECPLUSV2
template <typename Host>
void DoorControl<Host>::door_press_sent(DoorAction action, uint32_t now)
{
    auto& press = this->host_()->door_press_;
    press = DoorPressSent {
        .ms = now,
        // The opener's own state: a repeated STOPPED must not answer the press
        .before = this->host_()->flags_.closed_mark == ClosedMark::STOPPED_SHOWN_CLOSED ? DoorState::STOPPED : *this->host_()->door_state,
        // Where the door was headed: a press before this one, unanswered, may be moving it already
        .direction = this->press_direction_(action, this->effective_state_()),
        .unanswered = true,
    };
    if (action == DoorAction::STOP && this->host_()->door_pending_ != DoorPending::NONE) {
        this->arm_pending_expiry_(); // a busy line can hold the STOP: the wait runs from now
    }
    this->door_sent_(action);
}

// A door press, STOP included, sent at most PRESS_ANSWER_WAIT_MS ago and not answered by a report
template <typename Host>
bool DoorControl<Host>::press_unanswered_()
{
    const auto& press = this->host_()->door_press_;
    return press.unanswered && millis() - press.ms < PRESS_ANSWER_WAIT_MS;
}

template <typename Host>
DoorState DoorControl<Host>::press_direction_(DoorAction action, DoorState from)
{
    switch (action) {
    case DoorAction::OPEN:
        return from == DoorState::OPEN ? DoorState::OPEN : DoorState::OPENING;
    case DoorAction::CLOSE:
        return from == DoorState::CLOSED ? DoorState::CLOSED : DoorState::CLOSING;
    case DoorAction::TOGGLE:
        // From an end a toggle goes the other way; from STOPPED or moving, either way
        if (from == DoorState::OPEN) {
            return DoorState::CLOSING;
        }
        return from == DoorState::CLOSED ? DoorState::OPENING : DoorState::UNKNOWN;
    default:
        return DoorState::STOPPED; // a STOP
    }
}

template <typename Host>
void DoorControl<Host>::press_answered_(DoorState door_state)
{
    auto& press = this->host_()->door_press_;
    // A report answers the press if it shows its effect: a move its way or its end, or for a STOP or
    // an unknown toggle a change. A new STOPPED also does (the wall stopped it)
    bool answers;
    switch (press.direction) {
    case DoorState::OPENING:
        answers = opening_or_open(door_state);
        break;
    case DoorState::CLOSING:
        answers = closing_or_closed(door_state);
        break;
    default:
        answers = door_state != press.before;
    }
    if (answers || (door_state == DoorState::STOPPED && press.before != DoorState::STOPPED)) {
        press.unanswered = false;
    }
}
#endif

template <typename Host>
bool DoorControl<Host>::moving_(DoorState state)
{
    if (state == DoorState::OPENING || state == DoorState::CLOSING) {
        return true;
    }
#ifdef PROTOCOL_SECPLUSV2
    // An unanswered Toggle moves the door one way or the other (effective_state_())
    return state == DoorState::UNKNOWN && this->press_unanswered_();
#elif defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
    // A move's first steps, before the door reads moving: two steps the same way, not a
    // one-step wobble at an end
    return this->host_()->enc_travel_dir_ != 0 && millis() - this->host_()->enc_last_step_ms_ < ENC_STOPPED_WATCHDOG_MS
        && this->host_()->enc_move_gaps_ != 0 && this->host_()->enc_last_dir_ == this->host_()->enc_travel_dir_;
#else
    return false;
#endif
}

// How long a move by delta (a share of the travel, signed) takes, in ms; 0 with no duration learned
template <typename Host>
float DoorControl<Host>::move_ms_(float delta)
{
    return 1000 * delta * (delta > 0 ? *this->host_()->opening_duration : -*this->host_()->closing_duration);
}

template <typename Host>
void DoorControl<Host>::door_move_to_position(float position)
{
    // The move replaces what was not sent yet; a position close is held back again
    this->supersede_unsent_();
    // Moving, or a STOP on its way: stop first, then move. An unanswered press the same way goes out
    // again instead
    const float delta = position - *this->host_()->door_position;
    const DoorState way = delta > 0 ? DoorState::OPENING : (delta < 0 ? DoorState::CLOSING : DoorState::STOPPED);
    const DoorState state = this->effective_state_();
    const bool again = state != *this->host_()->door_state && state == way;
    if ((this->moving_(state) && !again) || this->host_()->door_pending_ != DoorPending::NONE) {
        this->host_()->door_pending_position_ = position;
        this->stop_then_(DoorPending::POSITION);
        return;
    }

    if (delta == 0) {
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        this->sends_nothing_();
        return;
    }

    const float operation_time = this->move_ms_(delta);
    if (operation_time == 0) {
        ESP_LOGW(TAG, "I don't know duration, ignoring move to position");
        return;
    }

    if (operation_time < MIN_POSITION_MOVE_MS) {
        // Its STOP would go out before the opener has taken the move, and the door would run to the end
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        this->sends_nothing_();
        return;
    }

#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
    if (this->press_reverses_(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE)) {
        this->warn_press_reverses_move_(position);
        return;
    }
#endif

    ESP_LOGD(TAG, "Moving to position %.2f in %.1fs", position,
        operation_time / 1000.0);

#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response.
    // door_move_to_position calls door_action() directly (not door_open/door_close)
    // so we must set this here as well.
    this->host_()->enc_intended_dir_ = (delta > 0) ? 1 : -1;
#endif
    // Its STOP is timed when the command goes out (door_sent_()); an earlier move's goes
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    this->host_()->door_pending_position_ = position;
    this->host_()->flags_.move_to_position = true;
    this->door_action(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE);
}

#ifdef RATGDO_USE_ENCODER
#ifdef PROTOCOL_SECPLUSV2
template <typename Host>
bool DoorControl<Host>::encoder_off_the_bottom_()
{
    if (!this->encoder_calibrated_() || !this->host_()->flags_.enc_dir_known) {
        return false; // not calibrated, or the closed end unknown: the opener's reports alone
    }
    const int16_t target_closed = this->host_()->flags_.reverse_encoder ? this->host_()->enc_max_ : this->host_()->enc_min_;
    return std::abs(this->host_()->enc_last_ - target_closed) > 1;
}
#endif

template <typename Host>
void DoorControl<Host>::on_encoder_update(int16_t raw)
{
    int16_t delta = static_cast<int16_t>(raw - this->host_()->enc_last_);
    this->host_()->enc_last_ = raw;

    if (delta == 0)
        return;
    this->host_()->encoder_sensor_->publish_state(static_cast<float>(raw));
#ifdef PROTOCOL_SECPLUSV2
    // The count, not the steps: a wobble or a settling step stays within a step of the closed end.
    // Only a step away from it: a door still settling after an early CLOSED has not left
    const ClosedMark mark = this->host_()->flags_.closed_mark;
    const bool away_from_closed = (delta > 0) != static_cast<bool>(this->host_()->flags_.reverse_encoder);
    if (mark != ClosedMark::LEFT && away_from_closed && this->encoder_off_the_bottom_()) {
        this->host_()->flags_.closed_mark = ClosedMark::LEFT;
        if (mark == ClosedMark::STOPPED_SHOWN_CLOSED) {
            // The opener's STOPPED, no longer shown as CLOSED; not a new report from it
            ESP_LOGD(TAG, "Encoder shows the door off the bottom, showing its STOPPED");
            this->received(DoorState::STOPPED, false);
        }
    }
#endif

    // Track direction so check_encoder_stopped knows which boundary we hit.
    const int8_t prev_dir = this->host_()->enc_last_dir_;
    this->host_()->enc_last_dir_ = (delta > 0) ? 1 : -1;

    // The largest gap between steps that carry on in the same direction within this move times the
    // stopped watchdog. A first step, or one after a turn, is not a gap: the door may have paused.
    const uint32_t now = millis();
    if (this->host_()->enc_travel_dir_ != 0 && this->host_()->enc_last_dir_ == prev_dir) {
        const uint32_t gap = now - this->host_()->enc_last_step_ms_;
        if (gap <= ENC_STOPPED_WATCHDOG_MAX_MS) {
            this->host_()->enc_move_gap_ms_ = std::max<uint16_t>(this->host_()->enc_move_gap_ms_, gap);
            if (this->host_()->enc_move_gaps_ < UINT8_MAX) {
                this->host_()->enc_move_gaps_++;
            }
        }
    }
    this->host_()->enc_last_step_ms_ = now;

    // Latch the travel direction from the first step of each move.
    // Subsequent steps opposite to the dominant direction are counted; only after
    // ENC_DIRECTION_CHANGE_THRESHOLD consecutive opposite steps is enc_travel_dir_
    // updated, filtering oscillations
    if (this->host_()->enc_travel_dir_ == 0) {
        this->host_()->enc_travel_dir_ = this->host_()->enc_last_dir_; // first step of a new move
        this->host_()->enc_reverse_count_ = 0;
#ifdef PROTOCOL_DRYCONTACT
        if (this->host_()->door_pending_ != DoorPending::NONE && this->host_()->door_pending_ != DoorPending::STOP) {
            // A command queued while the door was at rest kept a bounded expiry; now that the door
            // moves (a STOP pulse can start a resting door), the stopped watchdog ends the move
            this->host_()->cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
        }
#endif
    } else if (this->host_()->enc_last_dir_ != this->host_()->enc_travel_dir_) {
        if (++this->host_()->enc_reverse_count_ >= ENC_DIRECTION_CHANGE_THRESHOLD) {
            this->host_()->enc_travel_dir_ = this->host_()->enc_last_dir_; // confirmed real reversal
            this->host_()->enc_reverse_count_ = 0;
        }
    } else {
        this->host_()->enc_reverse_count_ = 0; // step agrees with dominant direction; reset counter
    }

    ESP_LOGD(TAG, "Encoder: step=%d min=%d max=%d", raw, this->host_()->enc_min_, this->host_()->enc_max_);

    const bool calibrated = this->host_()->flags_.enc_min_cal && this->host_()->flags_.enc_max_cal && this->host_()->enc_max_ != this->host_()->enc_min_;
    if (calibrated) {
        int16_t dist_closed = static_cast<int16_t>(std::abs(raw - this->host_()->enc_min_));
        int16_t dist_open = static_cast<int16_t>(std::abs(raw - this->host_()->enc_max_));
        float pos;
        if (dist_closed <= 1 && dist_closed <= dist_open) {
            pos = this->host_()->flags_.reverse_encoder ? 1.0f : 0.0f;
        } else if (dist_open <= 1 && dist_open < dist_closed) {
            pos = this->host_()->flags_.reverse_encoder ? 0.0f : 1.0f;
        } else {
            pos = (float)(raw - this->host_()->enc_min_) / (float)(this->host_()->enc_max_ - this->host_()->enc_min_);
            if (this->host_()->flags_.reverse_encoder)
                pos = 1.0f - pos;
        }
        this->host_()->door_position = clamp(pos, 0.0f, 1.0f);
    }

#ifdef PROTOCOL_DRYCONTACT
    // The encoder is the only door state source, so a calibration move reports motion too and a Stop is accepted
    constexpr bool report_motion = true;
#else
    const bool report_motion = calibrated;
#endif
    // A step that arms the motion wait records where the door sat before it
    if (this->host_()->encoder_motion_onset_ms_ == 0) {
        this->host_()->enc_rest_count_ = static_cast<int16_t>(raw - delta);
    }
    if (report_motion) {
        // Derive in_motion from enc_travel_dir_ (the confirmed dominant direction)
        // rather than enc_last_dir_ so that oscillation noise does not flip the
        // reported door state or cancel the move-to-position timer.
        // enc_travel_dir_ only changes after ENC_DIRECTION_CHANGE_THRESHOLD
        // consecutive opposite steps.
        int8_t effective_dir = (this->host_()->enc_travel_dir_ != 0) ? this->host_()->enc_travel_dir_ : this->host_()->enc_last_dir_;
        DoorState in_motion = (effective_dir > 0)
            ? (this->host_()->flags_.reverse_encoder ? DoorState::CLOSING : DoorState::OPENING)
            : (this->host_()->flags_.reverse_encoder ? DoorState::OPENING : DoorState::CLOSING);

        // Check if the door moved in the opposite direction from what was commanded.
#if ENC_DIRECTION_CORRECTION_ENABLED
        // Only once the latest step agrees with the latch: a slow door's latch can still hold the
        // last move's direction when the next move starts
        if (calibrated && this->host_()->enc_intended_dir_ != 0 && this->host_()->enc_last_dir_ == effective_dir) {
            bool correct = (in_motion == DoorState::OPENING) == (this->host_()->enc_intended_dir_ > 0);
#ifdef PROTOCOL_DRYCONTACT
            if (!correct && this->host_()->enc_intended_dir_ < 0 && *this->host_()->obstruction_state == ObstructionState::OBSTRUCTED) {
                // The opener reverses a close for its blocked beam: no retry while it stays blocked.
                // The door still reads CLOSING, so the protocol handles it as any reversal
                this->host_()->protocol_.on_obstructed();
                correct = true;
            }
#endif
            if (!correct) {
                int8_t intended = this->host_()->enc_intended_dir_;
                this->host_()->enc_intended_dir_ = 0; // clear — correction is firing
                ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
                    intended > 0 ? "open" : "close",
                    in_motion == DoorState::OPENING ? "opening" : "closing");
                // Cancelled with the pending command (a Toggle): it would restart the door the
                // Toggle stopped. A Stop, Open or Close replaces the retry and counts on this STOP
                this->host_()->set_timeout(TIMEOUT_DIR_CORRECTION, 500, [this] { this->door_action(DoorAction::STOP); });
                // Cancel the door_open/door_close query-state safety timer so it
                // doesn't fire a spurious OPEN/CLOSED state after the correction cycle.
                this->cancel_status_read_();
                // Retry once the encoder reports the door stopped
                this->set_pending_(intended > 0 ? DoorPending::RETRY_OPEN : DoorPending::RETRY_CLOSE);
            }
            // If correct direction: do NOT clear enc_intended_dir_ here.
            // It stays set so a mid-travel reversal (confirmed after
            // ENC_DIRECTION_CHANGE_THRESHOLD opposite ticks) can still trigger
            // the correction. check_encoder_stopped() clears it when the move ends.
        }
#endif // ENC_DIRECTION_CORRECTION_ENABLED
        this->encoder_received(in_motion);
    }
    // Back where the door sat, still shown at rest: the wait ends, so a move after it times from
    // its own first step
    if (this->host_()->enc_last_ == this->host_()->enc_rest_count_ && at_rest_(*this->host_()->door_state)) {
        this->host_()->encoder_motion_onset_ms_ = 0;
    }

    // Re-arm the stopped watchdog after the last pulse
    this->host_()->set_timeout(scheduler_ids::TIMEOUT_ENCODER_STOPPED, this->encoder_stopped_ms_(),
        [this] { this->check_encoder_stopped(); });
}

template <typename Host>
uint32_t DoorControl<Host>::encoder_stopped_ms_()
{
    // Openers slow down near the limit to arrive quietly (soft stop), so the gaps grow at the end of
    // every move: the largest one sets the watchdog, never a fixed time or the first gap.
    // This move's gaps once it has one, so a fast move after a slow one is not held; until then the
    // last real move's, or the longest watchdog before any is known
    const uint32_t gap = this->host_()->enc_move_gap_ms_ != 0 ? this->host_()->enc_move_gap_ms_ : this->host_()->enc_last_move_gap_ms_;
    if (gap == 0) {
        return ENC_STOPPED_WATCHDOG_MAX_MS;
    }
    return clamp(2 * gap, ENC_STOPPED_WATCHDOG_MS, ENC_STOPPED_WATCHDOG_MAX_MS);
}

template <typename Host>
void DoorControl<Host>::check_encoder_stopped()
{
    ESP_LOGI(TAG, "Encoder stopped: step=%d min=%d max=%d dir=%d", this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_, this->host_()->enc_travel_dir_);
#ifdef PROTOCOL_DRYCONTACT
    // The door is at rest, however it stopped (the wall button, even in a move's first steps): a
    // move's timer would now restart it. A move queued behind a STOP arms its own below
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#endif
    bool update_pref = false;

    // Use the latched travel direction rather than enc_last_dir_ so that
    // magnet-hover oscillations at a limit do not corrupt boundary classification.
    const bool decreasing = (this->host_()->enc_travel_dir_ < 0);

    // How long this move's door can coast after a STOP: the watchdog's own wait, before it resets
    const uint32_t coast_ms = this->encoder_stopped_ms_();
    // A real move's largest gap times the next move's first step; a wobble's few quick steps do not
    if (this->host_()->enc_move_gaps_ >= ENC_MIN_MOVE_GAPS) {
        this->host_()->enc_last_move_gap_ms_ = this->host_()->enc_move_gap_ms_;
    }
    this->host_()->enc_move_gap_ms_ = 0;
    this->host_()->enc_move_gaps_ = 0;
    // A stop ratgdo sent (Stop, a pulse while the door moves, a position timer, a correction) is
    // mid-travel, unless the door kept going past its coast (the wall button restarted it, or it
    // reversed) and stopped by itself later
    const uint32_t stop_ms = this->host_()->enc_stop_commanded_ms_;
    // Signed: the stop usually comes after the door's last step
    const bool stop_commanded = stop_ms != 0 && static_cast<int32_t>(this->host_()->enc_last_step_ms_ - stop_ms) <= static_cast<int32_t>(coast_ms);
    this->host_()->enc_stop_commanded_ms_ = 0;

    // Clear enc_travel_dir_ now so the next move starts with a fresh latch.
    this->host_()->enc_travel_dir_ = 0;
    this->host_()->enc_reverse_count_ = 0;
    // Clear enc_intended_dir_ so a stale intent from a previous ratgdo command
    // cannot trigger the wrong-direction correction on a subsequent wall-control command
    this->host_()->enc_intended_dir_ = 0;
    const DoorState boundary_state = decreasing
        ? (this->host_()->flags_.reverse_encoder ? DoorState::OPEN : DoorState::CLOSED)
        : (this->host_()->flags_.reverse_encoder ? DoorState::CLOSED : DoorState::OPEN);

    const bool calibrating = !this->host_()->flags_.enc_min_cal || !this->host_()->flags_.enc_max_cal;
    if (stop_commanded && calibrating) {
        // Calibrating: an end is only learned where the door stopped by itself. The count is
        // saved, so a reboot resumes from where the door is
        this->host_()->flags_.enc_position_stop_pending = false;
        update_pref = true;
        this->encoder_received(DoorState::STOPPED);
    } else if (calibrating) {
        // Calibrating: the first stop at this end learns it; a later one, before the other end
        // was seen, learns it again
        const bool first = decreasing ? !this->host_()->flags_.enc_min_cal : !this->host_()->flags_.enc_max_cal;
        this->learn_end_(decreasing);
        update_pref = true;
        this->encoder_received(boundary_state);
        if (first) {
            ESP_LOGD(TAG, "Encoder: initial %s boundary set to %d",
                LOG_STR_ARG(decreasing ? LOG_STR("lower(min)") : LOG_STR("upper(max)")), this->host_()->enc_last_);
        } else {
            ESP_LOGD(TAG, "Encoder: re-set %s boundary to %d",
                LOG_STR_ARG(decreasing ? LOG_STR("lower(min)") : LOG_STR("upper(max)")), this->host_()->enc_last_);
        }
    } else {
        // Both boundaries calibrated. If this stop was triggered by TIMEOUT_MOVE_TO_POSITION
        // (a mid-travel position command) the door may have landed within 1 step of a
        // boundary purely by coincidence. Skip snap/extension so we don't corrupt calibration.
        // Otherwise check if we stopped within 1 pulse of a limit.
        int16_t target_closed = this->host_()->flags_.reverse_encoder ? this->host_()->enc_max_ : this->host_()->enc_min_;
        int16_t target_open = this->host_()->flags_.reverse_encoder ? this->host_()->enc_min_ : this->host_()->enc_max_;
        int16_t dist_closed = static_cast<int16_t>(std::abs(this->host_()->enc_last_ - target_closed));
        int16_t dist_open = static_cast<int16_t>(std::abs(this->host_()->enc_last_ - target_open));

        // Past the end the door was moving towards (boundary_state)
        const bool beyond = decreasing ? (this->host_()->enc_last_ < this->host_()->enc_min_) : (this->host_()->enc_last_ > this->host_()->enc_max_);

        // The end the door is at, and whether it stopped past it
        DoorState at_end = DoorState::STOPPED;
        bool extended = false;
        if (this->host_()->flags_.enc_position_stop_pending) {
            this->host_()->flags_.enc_position_stop_pending = false;
        } else if (dist_closed <= 1 && dist_closed <= dist_open) {
            at_end = DoorState::CLOSED;
        } else if (dist_open <= 1 && dist_open < dist_closed) {
            at_end = DoorState::OPEN;
        } else if (beyond) {
            at_end = boundary_state;
            extended = true;
        }
        // The end moves only when the door stopped there moving towards it; a wobble that last
        // moved away from it is still at rest there, and the end is kept
        if (at_end == boundary_state) {
            this->learn_end_(decreasing);
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: %s boundary %s to %d (min=%d max=%d)", LOG_STR_ARG(DoorState_to_string(at_end)), LOG_STR_ARG(extended ? LOG_STR("extended") : LOG_STR("snapped")),
                this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_);
        }
        this->encoder_received(at_end);
    }

    if (update_pref) {
        this->encoder_save_();
    }
}

template <typename Host>
void DoorControl<Host>::learn_end_(bool decreasing)
{
    if (decreasing) {
        this->host_()->enc_min_ = this->host_()->enc_last_;
        this->host_()->flags_.enc_min_cal = true;
    } else {
        this->host_()->enc_max_ = this->host_()->enc_last_;
        this->host_()->flags_.enc_max_cal = true;
    }
}

template <typename Host>
void DoorControl<Host>::encoder_save_()
{
    RATGDOEncoderSettings s;
    s.min = this->host_()->enc_min_;
    s.max = this->host_()->enc_max_;
    s.last = this->host_()->enc_last_;
    s.min_calibrated = this->host_()->flags_.enc_min_cal;
#ifdef PROTOCOL_SECPLUSV2
    if (this->host_()->flags_.enc_dir_known) {
        s.min_calibrated |= ENC_SAVED_DIRECTION_KNOWN | (this->host_()->flags_.reverse_encoder ? ENC_SAVED_REVERSE : 0);
    }
#endif
    s.max_calibrated = this->host_()->flags_.enc_max_cal;
    this->host_()->encoder_pref_.save(&s);
}

template <typename Host>
void DoorControl<Host>::reset_encoder_calibration()
{
    this->host_()->enc_min_ = this->host_()->enc_max_ = this->host_()->enc_last_ = 0;
    this->host_()->flags_.enc_min_cal = this->host_()->flags_.enc_max_cal = false;
    this->host_()->enc_travel_dir_ = 0;
    this->host_()->enc_reverse_count_ = 0;
    this->encoder_save_(); // the direction learned stays: it is not part of the calibration
    if (this->host_()->encoder_sensor_ != nullptr)
        this->host_()->encoder_sensor_->publish_state(0.0f);
    ESP_LOGI(TAG, "Encoder calibration and step counter cleared; will re-learn on next full open/close cycle");
}

template <typename Host>
void DoorControl<Host>::encoder_apply_state(int16_t raw)
{
    int16_t target_closed = this->host_()->flags_.reverse_encoder ? this->host_()->enc_max_ : this->host_()->enc_min_;
    int16_t target_open = this->host_()->flags_.reverse_encoder ? this->host_()->enc_min_ : this->host_()->enc_max_;
    int16_t dist_closed = static_cast<int16_t>(std::abs(raw - target_closed));
    int16_t dist_open = static_cast<int16_t>(std::abs(raw - target_open));

    if (this->host_()->enc_max_ != this->host_()->enc_min_) {
        float pos = (float)(raw - this->host_()->enc_min_) / (float)(this->host_()->enc_max_ - this->host_()->enc_min_);
        if (this->host_()->flags_.reverse_encoder)
            pos = 1.0f - pos;
        this->host_()->door_position = clamp(pos, 0.0f, 1.0f);
    }

    ESP_LOGI(TAG, "Encoder: step=%d min=%d max=%d dist_closed=%d dist_open=%d reversed=%d",
        raw, this->host_()->enc_min_, this->host_()->enc_max_, dist_closed, dist_open, this->host_()->flags_.reverse_encoder);

    // The encoder's state, not the opener's: an end it shows is read again
    const DoorState state = dist_closed <= 1 && dist_closed <= dist_open ? DoorState::CLOSED
        : dist_open <= 1 && dist_open < dist_closed                      ? DoorState::OPEN
                                                                         : DoorState::STOPPED;
    this->received(state, false);
    this->confirm_inferred_end_(state);
}

template <typename Host>
void DoorControl<Host>::recalculate_encoder_state()
{
    if (this->encoder_calibrated_())
        encoder_apply_state(this->host_()->enc_last_);
}

template <typename Host>
void DoorControl<Host>::encoder_calibration_loaded(int16_t min, int16_t max, int16_t last, uint8_t min_calibrated, uint8_t max_calibrated)
{
    this->host_()->enc_min_ = min;
    this->host_()->enc_max_ = max;
    this->host_()->enc_last_ = last;
    this->host_()->flags_.enc_min_cal = (min_calibrated & ENC_SAVED_CALIBRATED) != 0;
    this->host_()->flags_.enc_max_cal = (max_calibrated & ENC_SAVED_CALIBRATED) != 0;
#ifdef PROTOCOL_SECPLUSV2
    this->host_()->flags_.enc_dir_known = (min_calibrated & ENC_SAVED_DIRECTION_KNOWN) != 0;
    this->host_()->flags_.reverse_encoder = (min_calibrated & ENC_SAVED_REVERSE) != 0;
    // The count is read at the STOPPED (encoder_off_the_bottom_())
    if (this->encoder_calibrated_() && this->host_()->flags_.enc_dir_known) {
        this->host_()->flags_.closed_mark = ClosedMark::CLOSED_REPORTED;
    }
#endif
}
#endif

template <typename Host>
void DoorControl<Host>::received(const ObstructionState obstruction_state)
{
    if (!this->host_()->flags_.obstruction_sensor_detected) {
        ESP_LOGD(TAG, "Obstruction: state=%s", LOG_STR_ARG(ObstructionState_to_string(obstruction_state)));
        // Not fast to update, but better than nothing when the obstruction sensor is not wired up
        this->host_()->obstruction_state = obstruction_state;
    }
}

template <typename Host>
void DoorControl<Host>::pin_obstruction(const bool obstructed)
{
    if (!obstructed) {
        this->host_()->flags_.obstruction_sensor_detected = true;
    }
#ifdef PROTOCOL_SECPLUSV1
    this->host_()->flags_.obstruction_pin = obstructed;
    this->host_()->obstruction_state = this->obstruction_shown_();
#elif defined(PROTOCOL_DRYCONTACT)
    const bool tripped = obstructed && *this->host_()->obstruction_state != ObstructionState::OBSTRUCTED;
    this->host_()->obstruction_state = obstructed ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
    if (tripped) {
        this->host_()->protocol_.on_obstructed();
    }
#else
    this->host_()->obstruction_state = obstructed ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
#endif
}

#ifdef PROTOCOL_SECPLUSV1
template <typename Host>
void DoorControl<Host>::opener_obstruction(const ObstructionState obstruction_state)
{
    this->host_()->flags_.obstruction_opener = obstruction_state == ObstructionState::OBSTRUCTED;
    this->host_()->obstruction_opener_ms_ = static_cast<uint16_t>(millis());
    if (!this->host_()->flags_.obstruction_sensor_detected) {
        this->host_()->received(obstruction_state);
    }
    this->publish_obstruction_sources_();
}

template <typename Host>
void DoorControl<Host>::age_opener_obstruction_(const uint32_t now)
{
    // 16 bits wrap after 65 s; checked every OBSTRUCTION_CHECK_PERIOD, long before
    if (this->host_()->flags_.obstruction_opener && static_cast<uint16_t>(now - this->host_()->obstruction_opener_ms_) >= OPENER_FRESH_MS) {
        this->host_()->flags_.obstruction_opener = false;
        this->publish_obstruction_sources_();
    }
}

template <typename Host>
void DoorControl<Host>::drop_opener_obstruction()
{
    if (this->host_()->flags_.obstruction_opener) {
        this->host_()->flags_.obstruction_opener = false;
        this->publish_obstruction_sources_();
    }
}

// The wait behind a STOP restarts rather than moving back by the slot (the scheduler gives no time
// left, and a deadline would cost RAM): it ends DOOR_STATE_CALLBACK_TIMEOUT after the last byte the
// queue put in a poll's place, which leaves time for two polls once the queue drains. Only a byte
// sent restarts it, and bytes come only from presses, so it outlasts that only while presses keep
// coming; the queue drains a few slots after they stop. A bare STOP keeps its first expiry, as in
// set_pending_()
template <typename Host>
void DoorControl<Host>::poll_slot_taken()
{
    const DoorPending pending = this->host_()->door_pending_;
    if (pending != DoorPending::NONE && pending != DoorPending::STOP) {
        this->arm_pending_expiry_();
    }
    if (this->host_()->flags_.obstruction_opener) {
        this->host_()->obstruction_opener_ms_ = static_cast<uint16_t>(millis());
    }
}

template <typename Host>
void DoorControl<Host>::publish_obstruction_sources_()
{
    if (this->host_()->flags_.obstruction_sensor_detected) {
        this->host_()->obstruction_state = this->obstruction_shown_();
    }
}
#endif

} // namespace esphome::ratgdo

#endif // RATGDO_DOOR_CONTROL_IMPL
