#pragma once
// Definitions of DoorControl (door_control.h). Compiled once, by ratgdo.cpp, which defines
// RATGDO_DOOR_CONTROL_IMPL and has TAG, the scheduler IDs and the logging macros in scope.
// ESPHome includes every component header in main.cpp, where none of these exist, so without the
// define this file is empty.
//
// Besides Host, the code uses these names from outside it, which a unit test has to supply:
// TAG, the scheduler_ids timeouts, ESP_LOG*, LOG_STR_ARG, DoorState_to_string, DoorAction_to_string,
// millis(), clamp(), round(), DOOR_POSITION_UNKNOWN, DOOR_DELTA_UNKNOWN, DOOR_STATE_CALLBACK_TIMEOUT, MIN_POSITION_MOVE_MS
// and RATGDOEncoderSettings. Through Host it also calls ESPHome-shaped members:
// encoder_sensor_->publish_state(), encoder_pref_.save(), set_timeout() and cancel_timeout().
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

// After a CLOSE sent to a closed door, when to read the status if it does not read CLOSED again
static constexpr uint32_t CLOSE_AT_CLOSED_CHECK_MS = 4000;

#ifdef RATGDO_USE_ENCODER
// The door is declared stopped when no pulse arrives for twice the largest gap between pulses of
// this move, but at least ENC_STOPPED_WATCHDOG_MS and at most ENC_STOPPED_WATCHDOG_MAX_MS. Before
// the move has a gap of its own, the last real move's (one with ENC_MIN_MOVE_GAPS gaps, not a
// wobble) times it, or the maximum until one is known after boot, so a slow door (one step every
// 2 s or more) is not declared stopped between steps.
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MS = 2000;
static constexpr uint32_t ENC_STOPPED_WATCHDOG_MAX_MS = 10000;
static constexpr uint8_t ENC_MIN_MOVE_GAPS = 3;

static constexpr int8_t ENC_DIRECTION_CHANGE_THRESHOLD = 3; // Number of consecutive ISR pulses in the opposite direction
                                                            // required to confirm a real direction reversal mid-travel.
#endif

template <typename Host>
void DoorControl<Host>::received(const DoorState reported)
{
    const DoorState door_state = this->press_answered_(reported);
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
        this->set_resolved_door_state(door_state);
        return;
    }

    if ((door_state == DoorState::OPENING || door_state == DoorState::CLOSING) && (proto_state == DoorState::OPEN || proto_state == DoorState::CLOSED || proto_state == DoorState::STOPPED)) {
        if (this->host_()->encoder_motion_onset_ms_ == 0) {
            this->host_()->encoder_motion_onset_ms_ = millis();
        } else if (millis() - this->host_()->encoder_motion_onset_ms_ > PROTOCOL_STALE_MS) {
            if (*this->host_()->manually_operated_state != ManuallyOperatedState::YES) {
                this->host_()->manually_operated_state = ManuallyOperatedState::YES;
            }
            this->set_resolved_door_state(door_state);
        }
    } else {
        this->host_()->encoder_motion_onset_ms_ = 0;
        if (door_state == DoorState::STOPPED || door_state == DoorState::OPEN || door_state == DoorState::CLOSED) {
#ifdef PROTOCOL_DRYCONTACT
            // Dry contact encoder builds have no limit switches: the encoder is the only source
            constexpr bool encoder_owns_ends = true;
#else
            // Security+ reports its own end states; the encoder's only count once manual operation latched
            const bool encoder_owns_ends = *this->host_()->manually_operated_state == ManuallyOperatedState::YES;
#endif
            if (encoder_owns_ends) {
                this->set_resolved_door_state(door_state);
            }
        }
    }
}
#endif

template <typename Host>
void DoorControl<Host>::set_resolved_door_state(const DoorState door_state)
{
    auto prev_door_state = *this->host_()->door_state;
    const bool at_rest = door_state == DoorState::OPEN || door_state == DoorState::CLOSED || door_state == DoorState::STOPPED;

    if (prev_door_state == door_state) {
        // An ignored command leaves the door where it was: what waits behind it runs on the
        // repeated report
        if (at_rest) {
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
    // opening duration calibration
    if (*this->host_()->opening_duration == 0) {
        if (door_state == DoorState::OPENING && prev_door_state == DoorState::CLOSED) {
            this->host_()->start_opening = started_ms;
        }
        if (door_state == DoorState::OPEN && prev_door_state == DoorState::OPENING && this->host_()->start_opening > 0) {
            auto duration = (arrived_ms - this->host_()->start_opening) / 1000;
            this->host_()->set_opening_duration(round(duration * 10) / 10);
        }
        if (door_state == DoorState::STOPPED) {
            this->host_()->start_opening = -1;
        }
    }
    // closing duration calibration
    if (*this->host_()->closing_duration == 0) {
        if (door_state == DoorState::CLOSING && prev_door_state == DoorState::OPEN) {
            this->host_()->start_closing = started_ms;
        }
        if (door_state == DoorState::CLOSED && prev_door_state == DoorState::CLOSING && this->host_()->start_closing > 0) {
            auto duration = (arrived_ms - this->host_()->start_closing) / 1000;
            this->host_()->set_closing_duration(round(duration * 10) / 10);
        }
        if (door_state == DoorState::STOPPED) {
            this->host_()->start_closing = -1;
        }
    }

    if (door_state == DoorState::OPENING) {
        // door started opening
        if (prev_door_state == DoorState::CLOSING) {
            this->host_()->door_position_update();
            this->host_()->cancel_position_sync_callbacks();
            this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
        }
        this->host_()->door_start_moving = now;
        this->host_()->door_start_position = *this->host_()->door_position;
        if (this->host_()->door_move_delta == DOOR_DELTA_UNKNOWN) {
            this->host_()->door_move_delta = 1.0 - this->host_()->door_start_position;
        }
        if (*this->host_()->opening_duration != 0) {
#ifdef RATGDO_USE_ENCODER
            if (this->host_()->encoder_sensor_ == nullptr)
#endif
                this->host_()->schedule_door_position_sync();
            // A move started from the wall or a remote has no command to arm this (#699); a
            // reversal keeps the query its move armed
            if (prev_door_state != DoorState::CLOSING) {
                this->query_status_unless_at_(DoorState::OPEN, *this->host_()->opening_duration);
            }
        }
    } else if (door_state == DoorState::CLOSING) {
        // door started closing
        if (prev_door_state == DoorState::OPENING) {
            this->host_()->door_position_update();
            this->host_()->cancel_position_sync_callbacks();
            this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
        }
        this->host_()->door_start_moving = now;
        this->host_()->door_start_position = *this->host_()->door_position;
        if (this->host_()->door_move_delta == DOOR_DELTA_UNKNOWN) {
            this->host_()->door_move_delta = 0.0 - this->host_()->door_start_position;
        }
        if (*this->host_()->closing_duration != 0) {
#ifdef RATGDO_USE_ENCODER
            if (this->host_()->encoder_sensor_ == nullptr)
#endif
                this->host_()->schedule_door_position_sync();
            if (prev_door_state != DoorState::OPENING) {
                this->query_status_unless_at_(DoorState::CLOSED, *this->host_()->closing_duration);
            }
        }
    } else if (door_state == DoorState::STOPPED) {
#ifdef RATGDO_USE_ENCODER
        if (this->host_()->encoder_sensor_ == nullptr)
#endif
            this->host_()->door_position_update();
        if (*this->host_()->door_position == DOOR_POSITION_UNKNOWN) {
            this->host_()->door_position = 0.5; // best guess
        }
        this->host_()->cancel_position_sync_callbacks();
        this->host_()->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
#ifdef RATGDO_USE_ENCODER
        this->host_()->enc_intended_dir_ = 0; // intent expires when door comes to rest
#endif
    } else if (door_state == DoorState::OPEN) {
        this->host_()->door_position = 1.0;
        this->host_()->cancel_position_sync_callbacks();
#ifdef RATGDO_USE_ENCODER
        this->host_()->enc_intended_dir_ = 0; // open intent satisfied
#endif
    } else if (door_state == DoorState::CLOSED) {
        this->host_()->door_position = 0.0;
        this->host_()->cancel_position_sync_callbacks();
#ifdef RATGDO_USE_ENCODER
        this->host_()->enc_intended_dir_ = 0; // close intent satisfied
#endif
    }

    if (at_rest) {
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
#ifdef PROTOCOL_SECPLUSV2
    // Outlasts a press's answer window, so a report deferred to its end still finds what waits
    uint32_t expiry_ms = std::max<uint32_t>(DOOR_STATE_CALLBACK_TIMEOUT, PRESS_ANSWER_WAIT_MS + 500);
#else
    uint32_t expiry_ms = DOOR_STATE_CALLBACK_TIMEOUT;
#endif
#if defined(RATGDO_USE_ENCODER) && defined(PROTOCOL_DRYCONTACT)
    if (this->host_()->encoder_sensor_ != nullptr) {
        if (pending != DoorPending::STOP && this->host_()->enc_travel_dir_ != 0) {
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
        const DoorPending pending = this->host_()->door_pending_;
        if (this->host_()->protocol_.door_command_queued()) {
            this->host_()->door_pending_ = DoorPending::NONE;
            if (!this->host_()->protocol_.door_command_late(millis())) {
                // A busy line holds the STOP, or a newer press that replaced it: wait again, up to
                // DOOR_MAX_WAIT_MS from the press
                this->set_pending_(pending);
            } else if (pending != DoorPending::STOP) {
                // Then what waits is dropped as a late door command is; a STOP still goes
                const bool opens = pending == DoorPending::OPEN || pending == DoorPending::RETRY_OPEN
                    || (pending == DoorPending::POSITION && this->host_()->door_pending_position_ > *this->host_()->door_position);
                secplus2::CommandQueue::log_late(DoorAction_to_string(opens ? DoorAction::OPEN : DoorAction::CLOSE));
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
#ifdef RATGDO_USE_ENCODER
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
        this->door_action(DoorAction::STOP);
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
        // Nothing reports this stop: freeze the estimate where the door stops, so a move queued
        // behind it is timed from there
        this->host_()->door_position_update();
        this->host_()->cancel_position_sync_callbacks();
#endif
    }
    this->set_pending_(next);
}

// Open while opening, or Close while closing: wait behind a STOP on its way, or else let a move
// to a position run to the end
template <typename Host>
void DoorControl<Host>::keep_moving_(DoorPending next)
{
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        this->set_pending_(next); // behind a STOP on its way, whose second toggle is still to go
    } else {
#ifdef PROTOCOL_SECPLUSV1
        // The door already moves as asked: a toggle an earlier command still has queued would turn it
        this->host_()->protocol_.drop_sequence();
#endif
        // The same for a door command queued behind the press the door is answering
        this->host_()->protocol_.cancel_queued_door_commands();
    }
}

// The door came to rest: run what was waiting for the STOP
template <typename Host>
void DoorControl<Host>::door_at_rest_(DoorState door_state)
{
    if (this->host_()->door_pending_ != DoorPending::NONE && this->press_unanswered_()) {
        // A report from before the press: what waits runs on the report that answers it, or on
        // the state it leaves when the answer window ends
        ESP_LOGV(TAG, "Report predates the press");
        this->host_()->set_timeout(TIMEOUT_DOOR_AT_REST_RETRY, this->press_wait_left_(), [this]() {
            const DoorState state = *this->host_()->door_state;
            if (state == DoorState::OPEN || state == DoorState::CLOSED || state == DoorState::STOPPED) {
                this->door_at_rest_(state);
            } else if (!this->moving_(state)) {
                // A moving door runs what waits when it stops; an unknown state never will
                ESP_LOGI(TAG, "Press unanswered, door %s; dropping the pending command",
                    LOG_STR_ARG(DoorState_to_string(state)));
                this->clear_pending_();
            }
        });
        return;
    }
    this->host_()->cancel_timeout(TIMEOUT_DOOR_AT_REST_RETRY);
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
                this->door_action(action); // the retry is sent once, with no intent to correct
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
            const DoorAction close_action = this->close_action_();
            this->door_action(close_action, DoorIntent::CLOSING);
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

// A Stop, Open, Toggle or position move during the closing delay calls off the close or toggle
// the delay holds back; true when there was one
#ifdef RATGDO_USE_CLOSING_DELAY
template <typename Host>
bool DoorControl<Host>::cancel_delayed_action_()
{
    if (*this->host_()->door_action_delayed != DoorActionDelayed::YES) {
        return false;
    }
    ESP_LOGD(TAG, "Delayed action cancelled");
    this->host_()->cancel_timeout(TIMEOUT_DOOR_ACTION);
    this->host_()->door_action_delayed = DoorActionDelayed::NO;
    if (!this->moving_(*this->host_()->door_state) && this->host_()->door_pending_ == DoorPending::NONE) {
        // The held-back close was the whole move: nothing moved, so its position timer, status
        // query and direction go with it. A moving door, or a STOP on its way, keeps its own
        this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
        this->host_()->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
#ifdef RATGDO_USE_ENCODER
        this->host_()->enc_intended_dir_ = 0;
#endif
        this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
    }
    return true;
}
#endif

template <typename Host>
void DoorControl<Host>::door_open()
{
    this->cancel_delayed_action_(); // then open as asked: at OPEN that sends nothing more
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
    this->warn_if_press_reverses_(DoorAction::OPEN);
#endif
    this->door_action(DoorAction::OPEN);

    if (*this->host_()->opening_duration > 0) {
        this->query_status_unless_at_(DoorState::OPEN, *this->host_()->opening_duration);
    }
}

#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
// Where a pulse sends a door stopped mid-travel: OPEN or CLOSE with an output of its own goes that
// way; otherwise it is a press of the single button, and the opener reverses its last move
template <typename Host>
DoorState DoorControl<Host>::state_after_press_(DoorAction action)
{
    if (this->host_()->protocol_.has_output_for(action)) {
        return action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    }
    return this->host_()->stopped_from_ == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
}

// Whether the pulse for an Open (OPEN) or a Close (CLOSE or the TOGGLE fallback) sends a door
// stopped mid-travel the other way: one button press reverses its last move
template <typename Host>
bool DoorControl<Host>::press_reverses_(DoorAction action)
{
    const DoorState wanted = action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    return *this->host_()->door_state == DoorState::STOPPED && this->state_after_press_(action) != wanted;
}

template <typename Host>
void DoorControl<Host>::warn_if_press_reverses_(DoorAction action)
{
    if (this->press_reverses_(action)) {
        // Choosing the presses per opener would avoid this (issue #775)
        ESP_LOGW(TAG, "One button press reverses the stopped door's last move: it goes the other way");
    }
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
    const DoorState state = this->effective_state_();
    if (state == DoorState::CLOSING) {
        this->keep_moving_(DoorPending::CLOSE);
        return;
    }

    if (state == DoorState::OPENING || this->toggle_unanswered_()) {
        // have to stop door first, otherwise close command is ignored; a Toggle from STOPPED may
        // have started it either way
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
    // The last command wins: a door command still queued goes now, not after a closing delay, and
    // also at CLOSED, where a toggle-close sends nothing
    this->host_()->protocol_.cancel_queued_door_commands();
    if (!use_toggle || *this->host_()->door_state == DoorState::OPEN || *this->host_()->door_state == DoorState::STOPPED) {
        if (use_toggle) {
            ESP_LOGD(TAG, "No obstruction sensors detected. Close using TOGGLE.");
        }
#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
        this->warn_if_press_reverses_(close_action);
#endif
#ifdef RATGDO_USE_ENCODER
        // Record intended direction so on_encoder_update can detect a wrong-way GDO response;
        // not when the door is already closed and nothing will move
        if (*this->host_()->door_state != DoorState::CLOSED) {
            this->host_()->enc_intended_dir_ = -1;
        }
#endif
        this->door_action(close_action, DoorIntent::CLOSING);
    }

    if (*this->host_()->closing_duration > 0) {
        float closing_delay_s = 0;
#ifdef RATGDO_USE_CLOSING_DELAY
        // door_action() holds the close back by closing_delay before the door starts moving
        closing_delay_s = *this->host_()->closing_delay;
#endif
        this->query_status_unless_at_(DoorState::CLOSED, closing_delay_s + *this->host_()->closing_duration);
    }
}

// Query the status 2 s after the door should have reached `end`, in case its report was lost
template <typename Host>
void DoorControl<Host>::query_status_unless_at_(DoorState end, float after_s)
{
    this->host_()->set_timeout(TIMEOUT_DOOR_QUERY_STATE, (after_s + 2) * 1000, [this, end]() {
        if (*this->host_()->door_state != end) {
            this->host_()->query_status();
        }
    });
}

template <typename Host>
void DoorControl<Host>::door_stop()
{
    const bool cancelled = this->cancel_delayed_action_();
    // A STOP on its way means the door moves, even while its state still reads at rest (a
    // correction caught early): the Stop then replaces what waited behind it. On a limit-switch
    // board a door that settled to STOPPED gets no second pulse, which would restart it; a door
    // restarted from the wall is not seen, and a Toggle stops it
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        // Drop what was queued behind the STOP on its way, and do not send a second pulse
        ESP_LOGD(TAG, "Stop already sent, waiting for the door to stop");
    } else if (!this->moving_(this->effective_state_())
        && !this->toggle_unanswered_()) {
        // A Toggle still unanswered moves the door one way or the other (from STOPPED): the STOP
        // goes. An Open at OPEN or a Close at CLOSED moves nothing
        // A door command not yet sent would start the door after this Stop: call it off too
        const bool unsent = this->host_()->protocol_.cancel_queued_door_commands();
        if (!cancelled && !unsent) {
            ESP_LOGW(TAG, "The door is not moving.");
        }
        return; // calling off a held-back close or an unsent command is then the whole Stop
    }
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION); // its STOP would restart the door
    this->stop_then_(DoorPending::STOP);
}

template <typename Host>
void DoorControl<Host>::door_command_dropped()
{
    if (this->moving_(*this->host_()->door_state)) {
        return; // the move under way keeps its stop timer and direction
    }
    // A move to a position would send its STOP to a door that never started
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    this->forget_unsent_move_();
#ifdef RATGDO_USE_ENCODER
    this->host_()->enc_intended_dir_ = 0; // no move under way to correct
#endif
}

template <typename Host>
void DoorControl<Host>::door_command_replaced()
{
    // Its move to a position would stop the newer command; the newer command set the direction
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    this->forget_unsent_move_();
}

// An unsent move's delta would time the next move the other way, unless a move is under way
template <typename Host>
void DoorControl<Host>::forget_unsent_move_()
{
    if (!this->moving_(*this->host_()->door_state)) {
        this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
    }
}

template <typename Host>
void DoorControl<Host>::door_toggle()
{
    if (this->cancel_delayed_action_() && *this->host_()->door_state != DoorState::CLOSED) {
        return; // a second press calls the first off; at CLOSED the Toggle opens the door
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
    this->clear_pending_();
#endif
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
#ifdef RATGDO_USE_ENCODER
    this->host_()->enc_intended_dir_ = 0; // the opener picks the direction of a toggle
#endif
    this->door_action(DoorAction::TOGGLE);
}

template <typename Host>
void DoorControl<Host>::door_action(DoorAction action, DoorIntent intent)
{
#ifdef RATGDO_USE_CLOSING_DELAY
    if (*this->host_()->closing_delay > 0 && (action == DoorAction::CLOSE || (action == DoorAction::TOGGLE && *this->host_()->door_state != DoorState::CLOSED))) {
        this->host_()->door_action_delayed = DoorActionDelayed::YES;
        this->host_()->set_timeout(TIMEOUT_DOOR_ACTION, *this->host_()->closing_delay * 1000, [this, action, intent] {
            this->host_()->door_action_delayed = DoorActionDelayed::NO;
            this->send_action_(action, intent);
        });
        return;
    }
#endif
    this->send_action_(action, intent);
}

template <typename Host>
void DoorControl<Host>::send_action_(DoorAction action, DoorIntent intent)
{
    if (this->repeats_sent_press_(action, intent)) {
        // Decided on a state from before the first press: sending it again would move the door
        // twice. It still replaces the door commands queued since
#ifdef PROTOCOL_SECPLUSV2
        this->host_()->protocol_.replace_queued_door_commands();
#endif
        ESP_LOGI(TAG, "Door command already sent");
        return;
    }
    [[maybe_unused]] const DoorState state = *this->host_()->door_state; // read by dry contact builds
#ifdef RATGDO_USE_ENCODER
    // Marked when the pulse goes out, which a closing delay holds back; Security+ 2.0 marks it
    // again when a busy line lets it go (door_press_sent)
    this->mark_stop_commanded_(action);
#endif
#ifdef PROTOCOL_DRYCONTACT
    // A pulse while the door moves with no output of its own is a press of the single button,
    // which stops the opener (or reverses it, on some): what comes next waits for it to settle
    // An Open at OPEN or a Close at CLOSED sends no pulse at all
    const bool no_op = (action == DoorAction::OPEN && state == DoorState::OPEN) || (action == DoorAction::CLOSE && state == DoorState::CLOSED);
    const bool moving_press = action != DoorAction::STOP && !no_op && this->host_()->door_pending_ == DoorPending::NONE
        && this->moving_(state) && !this->host_()->protocol_.has_output_for(action);
#ifdef RATGDO_USE_ENCODER
    if (moving_press) {
        this->set_pending_(DoorPending::STOP); // the encoder sees where it goes
        // The press stops the door rather than moving it the named way: its coast is not a wrong way
        this->host_()->enc_intended_dir_ = 0;
    }
#else
    if (action != DoorAction::STOP && state == DoorState::STOPPED) {
        // A pulse from a stop mid-travel starts the door again, and nothing reports it: record
        // where it goes. That also starts the position estimate, after any closing delay
        this->set_resolved_door_state(this->state_after_press_(action));
    } else if (moving_press) {
        // Nothing reports the stop: settle it as a STOP would, from where the press caught it
        this->host_()->door_position_update();
        this->host_()->cancel_position_sync_callbacks();
        this->set_pending_(DoorPending::STOP);
    } else if (action != DoorAction::STOP && (state == DoorState::OPENING || state == DoorState::CLOSING)) {
        // An output of its own drives the moving door the way it names
        this->set_resolved_door_state(action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING);
    }
#endif
#endif
    this->host_()->protocol_.door_action(action, intent);
}

// The door state, or the direction of a press not yet answered: a Stop right after an Open stops it
#ifdef RATGDO_USE_ENCODER
// A STOP, or any pulse while the door moves (also in the half second before its motion is
// reported), can stop it mid-travel: the encoder must not learn where it stops as an end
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

template <typename Host>
DoorState DoorControl<Host>::effective_state_()
{
    // The newest press unanswered goes ahead of a report from before it, a move included
    const DoorState in_flight = this->press_in_flight_();
    return in_flight == DoorState::UNKNOWN ? *this->host_()->door_state : in_flight;
}

#ifdef PROTOCOL_SECPLUSV2
template <typename Host>
void DoorControl<Host>::door_press_sent(DoorAction action, DoorIntent intent)
{
    auto& press = this->host_()->door_press_;
    if (action != DoorAction::STOP) {
        press.motor_on = false; // a MOTOR_ON between this press and a STOP behind it counts
    }
#ifdef RATGDO_USE_ENCODER
    this->mark_stop_commanded_(action); // a busy line can hold it past the coast window
#endif
    // Where the door was headed: a press before this one, unanswered, may be moving it already
    press.direction = this->press_direction_(action, intent, this->effective_state_());
    press.ms = millis();
    press.action = action;
    press.before = *this->host_()->door_state;
    press.intent = intent;
    press.unanswered = true;
    const DoorPending pending = this->host_()->door_pending_;
    if (action == DoorAction::STOP && pending != DoorPending::NONE) {
        // A busy line can hold the STOP: the wait for its answer runs from now
        this->host_()->door_pending_ = DoorPending::NONE;
        this->set_pending_(pending);
    }
    if (action == DoorAction::CLOSE && press.before == DoorState::CLOSED) {
        // #298: openers answer a CLOSE at CLOSED with CLOSING and nothing after. Timed from the
        // CLOSE going out, after any closing delay or busy line
        this->host_()->set_timeout(TIMEOUT_CLOSE_AT_CLOSED, CLOSE_AT_CLOSED_CHECK_MS, [this]() {
            if (*this->host_()->door_state != DoorState::CLOSED) {
                this->host_()->query_status();
            }
        });
    }
}

// A door press, STOP included, sent at most PRESS_ANSWER_WAIT_MS ago and not answered by a report
template <typename Host>
bool DoorControl<Host>::press_unanswered_()
{
    const auto& press = this->host_()->door_press_;
    return press.unanswered && millis() - press.ms < PRESS_ANSWER_WAIT_MS;
}

template <typename Host>
uint32_t DoorControl<Host>::press_wait_left_()
{
    return PRESS_ANSWER_WAIT_MS - (millis() - this->host_()->door_press_.ms);
}

template <typename Host>
bool DoorControl<Host>::toggle_unanswered_()
{
    return this->press_unanswered_() && this->host_()->door_press_.action == DoorAction::TOGGLE;
}

template <typename Host>
DoorState DoorControl<Host>::press_direction_(DoorAction action, DoorIntent intent, DoorState from)
{
    switch (intent) {
    case DoorIntent::OPENING:
        return from == DoorState::OPEN ? DoorState::UNKNOWN : DoorState::OPENING;
    case DoorIntent::CLOSING:
        // A TOGGLE for a Close is only sent to a door that is not closed
        return from == DoorState::CLOSED && action != DoorAction::TOGGLE ? DoorState::UNKNOWN : DoorState::CLOSING;
    default:
        if (action != DoorAction::TOGGLE) {
            return DoorState::UNKNOWN; // a STOP
        }
        // A user's toggle: from an end it goes the other way, from STOPPED either way
        if (from == DoorState::OPEN) {
            return DoorState::CLOSING;
        }
        return from == DoorState::CLOSED ? DoorState::OPENING : DoorState::UNKNOWN;
    }
}

// A report answers the last press if it shows the press's effect: a move its way or its end, or
// for a STOP or a toggle of unknown direction a change. A new STOPPED also does: the wall stopped
// it. One like the state before can predate it, as can a move the other way (an earlier press's)
template <typename Host>
bool DoorControl<Host>::answers_press_(DoorState door_state)
{
    const auto& press = this->host_()->door_press_;
    if (door_state == DoorState::STOPPED && press.before != DoorState::STOPPED) {
        return true;
    }
    switch (press.direction) {
    case DoorState::OPENING:
        return door_state == DoorState::OPENING || door_state == DoorState::OPEN;
    case DoorState::CLOSING:
        return door_state == DoorState::CLOSING || door_state == DoorState::CLOSED;
    default:
        return door_state != press.before;
    }
}

template <typename Host>
DoorState DoorControl<Host>::press_in_flight_()
{
    return this->press_unanswered_() ? this->host_()->door_press_.direction : DoorState::UNKNOWN;
}

template <typename Host>
DoorState DoorControl<Host>::press_answered_(DoorState door_state)
{
    auto& press = this->host_()->door_press_;
    const bool stop_answered = press.unanswered && press.action == DoorAction::STOP;
    if (this->answers_press_(door_state)) {
        press.unanswered = false;
    }
    if (stop_answered && !press.motor_on && door_state == DoorState::STOPPED && *this->host_()->door_state == DoorState::CLOSED
        && *this->host_()->door_position == 0.0f) {
        // A STOP that beat the motor is answered STOPPED with no OPENING and no MOTOR_ON: still closed
        ESP_LOGI(TAG, "Door never left CLOSED");
        return DoorState::CLOSED;
    }
    return door_state;
}

// A Close sent as a TOGGLE again while the first is unanswered: a second TOGGLE would reverse
// the door. OPEN, CLOSE and STOP go again, as the same press twice does nothing more, and a
// retry recovers one the opener missed
template <typename Host>
bool DoorControl<Host>::repeats_sent_press_(DoorAction action, DoorIntent intent)
{
    const auto& press = this->host_()->door_press_;
    return action == DoorAction::TOGGLE && intent == DoorIntent::CLOSING && press.unanswered && press.action == DoorAction::TOGGLE
        && press.intent == DoorIntent::CLOSING && millis() - press.ms < PRESS_REPEAT_MS;
}
#endif

template <typename Host>
bool DoorControl<Host>::moving_(DoorState state)
{
    if (state == DoorState::OPENING || state == DoorState::CLOSING) {
        return true;
    }
#if defined(PROTOCOL_DRYCONTACT) && defined(RATGDO_USE_ENCODER)
    // A move's first steps, before the door reads moving: two steps the same way, not a
    // one-step wobble at an end
    return this->host_()->enc_travel_dir_ != 0 && millis() - this->host_()->enc_last_step_ms_ < ENC_STOPPED_WATCHDOG_MS
        && this->host_()->enc_move_gaps_ != 0 && this->host_()->enc_last_dir_ == this->host_()->enc_travel_dir_;
#else
    return false;
#endif
}

template <typename Host>
void DoorControl<Host>::door_move_to_position(float position)
{
    // The move replaces what the closing delay holds back; a position close is held back again
    this->cancel_delayed_action_();
    // Moving, or a STOP on its way: (stop first, then) move once the door is at rest
    if (this->moving_(*this->host_()->door_state) || this->host_()->door_pending_ != DoorPending::NONE) {
        this->host_()->door_pending_position_ = position;
        this->stop_then_(DoorPending::POSITION);
        return;
    }

    // The last command wins, even one that finds the door already there. Before arming the stop
    // timer: a delayed CLOSE replacing the queued command later would cancel it
    this->host_()->protocol_.cancel_queued_door_commands();
    auto delta = position - *this->host_()->door_position;
    if (delta == 0) {
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        return;
    }

    auto duration = delta > 0 ? *this->host_()->opening_duration : -*this->host_()->closing_duration;
    if (duration == 0) {
        ESP_LOGW(TAG, "I don't know duration, ignoring move to position");
        return;
    }

    auto operation_time = 1000 * duration * delta;
    if (operation_time < MIN_POSITION_MOVE_MS) {
        // Its STOP would go out before the opener has taken the move, and the door would run to the end
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        return;
    }

#if defined(PROTOCOL_DRYCONTACT) && !defined(RATGDO_USE_ENCODER)
    if (this->press_reverses_(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE)) {
        ESP_LOGW(TAG, "A press would move the door the other way; not moving to position %.2f", position);
        return;
    }
#endif

    this->host_()->door_move_delta = delta;
    ESP_LOGD(TAG, "Moving to position %.2f in %.1fs", position,
        operation_time / 1000.0);

#ifdef RATGDO_USE_ENCODER
    // Record intended direction so on_encoder_update can detect a wrong-way GDO response.
    // door_move_to_position calls door_action() directly (not door_open/door_close)
    // so we must set this here as well.
    this->host_()->enc_intended_dir_ = (delta > 0) ? 1 : -1;
#endif
    this->door_action(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE);
#ifdef RATGDO_USE_CLOSING_DELAY
    // door_action() holds a close back by the closing delay: the move runs from the pulse
    if (delta < 0) {
        operation_time += *this->host_()->closing_delay * 1000;
    }
#endif
    this->host_()->set_timeout(TIMEOUT_MOVE_TO_POSITION, operation_time,
        [this] {
#ifdef RATGDO_USE_ENCODER
            this->host_()->flags_.enc_position_stop_pending = true;
#endif
            this->stop_then_(DoorPending::STOP);
        });
}

#ifdef RATGDO_USE_ENCODER
template <typename Host>
void DoorControl<Host>::on_encoder_update(int16_t raw)
{
    int16_t delta = static_cast<int16_t>(raw - this->host_()->enc_last_);
    this->host_()->enc_last_ = raw;

    if (delta == 0)
        return;

    this->host_()->encoder_sensor_->publish_state(static_cast<float>(raw));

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
            if (!correct) {
                int8_t intended = this->host_()->enc_intended_dir_;
                this->host_()->enc_intended_dir_ = 0; // clear — correction is firing
                ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
                    intended > 0 ? "open" : "close",
                    in_motion == DoorState::OPENING ? "opening" : "closing");
                // Cancelled with the pending command (a Toggle): it would restart the door the
                // Toggle stopped. A Stop, Open or Close replaces the retry and counts on this STOP
                this->host_()->set_timeout(TIMEOUT_DIR_CORRECTION, 500, [this] {
                    this->door_action(DoorAction::STOP);
                });
                // Cancel the door_open/door_close query-state safety timer so it
                // doesn't fire a spurious OPEN/CLOSED state after the correction cycle.
                this->host_()->cancel_timeout(TIMEOUT_DOOR_QUERY_STATE);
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

    if (stop_commanded && (!this->host_()->flags_.enc_min_cal || !this->host_()->flags_.enc_max_cal)) {
        // Calibrating: an end is only learned where the door stopped by itself. The count is
        // saved, so a reboot resumes from where the door is
        this->host_()->flags_.enc_position_stop_pending = false;
        update_pref = true;
        this->encoder_received(DoorState::STOPPED);
    } else if ((!this->host_()->flags_.enc_min_cal && decreasing) || (!this->host_()->flags_.enc_max_cal && !decreasing)) {
        // First time seeing this boundary direction — calibrate it.
        if (decreasing) {
            this->host_()->enc_min_ = this->host_()->enc_last_;
            this->host_()->flags_.enc_min_cal = true;
        } else {
            this->host_()->enc_max_ = this->host_()->enc_last_;
            this->host_()->flags_.enc_max_cal = true;
        }
        update_pref = true;
        this->encoder_received(boundary_state);
        ESP_LOGD(TAG, "Encoder: initial %s boundary set to %d",
            decreasing ? "lower(min)" : "upper(max)", this->host_()->enc_last_);
    } else if (!this->host_()->flags_.enc_min_cal || !this->host_()->flags_.enc_max_cal) {
        // Hit the same direction twice before the other end was seen — update this end.
        if (decreasing) {
            this->host_()->enc_min_ = this->host_()->enc_last_;
            this->host_()->flags_.enc_min_cal = true;
        } else {
            this->host_()->enc_max_ = this->host_()->enc_last_;
            this->host_()->flags_.enc_max_cal = true;
        }
        update_pref = true;
        this->encoder_received(boundary_state);
        ESP_LOGD(TAG, "Encoder: re-set %s boundary to %d",
            decreasing ? "lower(min)" : "upper(max)", this->host_()->enc_last_);
    } else {
        // Both boundaries calibrated. If this stop was triggered by TIMEOUT_MOVE_TO_POSITION
        // (a mid-travel position command) the door may have landed within 1 step of a
        // boundary purely by coincidence. Skip snap/extension so we don't corrupt calibration.
        // Otherwise check if we stopped within 1 pulse of a limit.
        int16_t target_closed = this->host_()->flags_.reverse_encoder ? this->host_()->enc_max_ : this->host_()->enc_min_;
        int16_t target_open = this->host_()->flags_.reverse_encoder ? this->host_()->enc_min_ : this->host_()->enc_max_;
        int16_t dist_closed = static_cast<int16_t>(std::abs(this->host_()->enc_last_ - target_closed));
        int16_t dist_open = static_cast<int16_t>(std::abs(this->host_()->enc_last_ - target_open));

        // Define approaching flags dynamically
        const bool approaching_closed = (decreasing == !this->host_()->flags_.reverse_encoder);
        const bool approaching_open = (decreasing == this->host_()->flags_.reverse_encoder);

        // A door moving 'beyond' a limit is just moving towards it and overshooting.
        // So beyond_open means it is approaching OPEN and overshot.
        const bool beyond_open = approaching_open && (decreasing ? (this->host_()->enc_last_ < this->host_()->enc_min_) : (this->host_()->enc_last_ > this->host_()->enc_max_));
        const bool beyond_closed = approaching_closed && (decreasing ? (this->host_()->enc_last_ < this->host_()->enc_min_) : (this->host_()->enc_last_ > this->host_()->enc_max_));

        if (this->host_()->flags_.enc_position_stop_pending) {
            this->host_()->flags_.enc_position_stop_pending = false;
            this->encoder_received(DoorState::STOPPED);
        } else if (dist_closed <= 1 && dist_closed <= dist_open) {
            // Snap the CLOSED boundary only when approaching CLOSED; a wobble that last moved away
            // from it is still at rest there, and the end is kept
            if (approaching_closed) {
                if (decreasing)
                    this->host_()->enc_min_ = this->host_()->enc_last_;
                else
                    this->host_()->enc_max_ = this->host_()->enc_last_;
                update_pref = true;
                ESP_LOGI(TAG, "Encoder: CLOSED boundary snapped to %d (min=%d max=%d)", this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_);
            }
            this->encoder_received(DoorState::CLOSED);
        } else if (dist_open <= 1 && dist_open < dist_closed) {
            // The same at OPEN
            if (approaching_open) {
                if (decreasing)
                    this->host_()->enc_min_ = this->host_()->enc_last_;
                else
                    this->host_()->enc_max_ = this->host_()->enc_last_;
                update_pref = true;
                ESP_LOGI(TAG, "Encoder: OPEN boundary snapped to %d (min=%d max=%d)", this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_);
            }
            this->encoder_received(DoorState::OPEN);
        } else if (beyond_open) {
            // Door stopped past the known OPEN boundary — extend it and snap OPEN.
            if (decreasing)
                this->host_()->enc_min_ = this->host_()->enc_last_;
            else
                this->host_()->enc_max_ = this->host_()->enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: OPEN boundary extended to %d (min=%d max=%d)", this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_);
            this->encoder_received(DoorState::OPEN);
        } else if (beyond_closed) {
            // Door stopped past the known CLOSED boundary — extend it and snap CLOSED.
            if (decreasing)
                this->host_()->enc_min_ = this->host_()->enc_last_;
            else
                this->host_()->enc_max_ = this->host_()->enc_last_;
            update_pref = true;
            ESP_LOGI(TAG, "Encoder: CLOSED boundary extended to %d (min=%d max=%d)", this->host_()->enc_last_, this->host_()->enc_min_, this->host_()->enc_max_);
            this->encoder_received(DoorState::CLOSED);
        } else {
            this->encoder_received(DoorState::STOPPED);
        }
    }

    if (update_pref) {
        RATGDOEncoderSettings s;
        s.min = this->host_()->enc_min_;
        s.max = this->host_()->enc_max_;
        s.last = this->host_()->enc_last_;
        s.min_calibrated = this->host_()->flags_.enc_min_cal;
        s.max_calibrated = this->host_()->flags_.enc_max_cal;
        this->host_()->encoder_pref_.save(&s);
    }
}

template <typename Host>
void DoorControl<Host>::reset_encoder_calibration()
{
    this->host_()->enc_min_ = this->host_()->enc_max_ = this->host_()->enc_last_ = 0;
    this->host_()->flags_.enc_min_cal = this->host_()->flags_.enc_max_cal = false;
    this->host_()->enc_travel_dir_ = 0;
    this->host_()->enc_reverse_count_ = 0;
    RATGDOEncoderSettings s;
    s.min = 0;
    s.max = 0;
    s.last = 0;
    s.min_calibrated = false;
    s.max_calibrated = false;
    this->host_()->encoder_pref_.save(&s);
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

    if (dist_closed <= 1 && dist_closed <= dist_open) {
        this->received(DoorState::CLOSED);
    } else if (dist_open <= 1 && dist_open < dist_closed) {
        this->received(DoorState::OPEN);
    } else {
        this->received(DoorState::STOPPED);
    }
}

template <typename Host>
void DoorControl<Host>::recalculate_encoder_state()
{
    if (this->host_()->flags_.enc_min_cal && this->host_()->flags_.enc_max_cal && this->host_()->enc_max_ != this->host_()->enc_min_)
        encoder_apply_state(this->host_()->enc_last_);
}
#endif

} // namespace esphome::ratgdo

#endif // RATGDO_DOOR_CONTROL_IMPL
