#pragma once
// Definitions of DoorControl (door_control.h). Compiled once, by door_control.cpp, which defines
// RATGDO_DOOR_CONTROL_IMPL and has TAG, the scheduler IDs and the logging macros in scope.
// ESPHome includes every component header in main.cpp, where none of these exist, so without the
// define this file is empty.
//
// Besides Host, the code uses these names from outside it, which a unit test has to supply:
// TAG, the scheduler_ids timeouts, ESP_LOG*, LOG_STR_ARG, DoorState_to_string, DoorAction_to_string,
// ObstructionState_to_string,
// millis(), clamp() and round(). Through Host it also calls ESPHome-shaped members:
// set_timeout(), cancel_timeout(), set_interval(), cancel_interval() and obstruction_state.
//
// Only RATGDO_USE_CLOSING_DELAY selects code here. What a protocol does differently is a hook in its
// door header (DoorProtocolContract), and what a door encoder adds is a call into the base,
// DoorEncoder (door_encoder.h), which has an answer for a board without one.
#ifdef RATGDO_DOOR_CONTROL_IMPL

#include "door_control.h"

#include <algorithm>
#include <cinttypes>
#include <cmath>

namespace esphome::ratgdo {

// How often the position is estimated while the door moves
static constexpr uint32_t POSITION_SYNC_MS = 500;
// A position move shorter than this is skipped: its STOP would go out before the opener has taken
// the move (a Security+ 2.0 press is released after 150 ms, a dry contact pulse lasts 500 ms)
static constexpr float MIN_POSITION_MOVE_MS = 1000;
// How often a move's STOP waits for a door that has not left its end yet, and how long each time
static constexpr uint8_t POSITION_STOP_WAITS = 20;
static constexpr uint32_t POSITION_STOP_WAIT_MS = 100;

// Status read delay after an Open at OPEN or a Close at CLOSED (#298: answered CLOSING only)
static constexpr float AT_END_STATUS_READ_S = 2;

template <typename Host>
void DoorControl<Host>::received(const DoorState reported, bool from_opener)
{
    if (from_opener && this->report_past_end_(reported)) {
        return;
    }
    const DoorState door_state = protocol_t<Host>::door_state_received(*this->host_(), reported, from_opener);
    if (this->report_received_(door_state)) {
        return;
    }
    this->set_resolved_door_state(door_state);
}

template <typename Host>
void DoorControl<Host>::set_resolved_door_state(const DoorState door_state)
{
    auto prev_door_state = *this->host_()->door_state;
    const bool at_rest = state_at_rest(door_state);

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

    protocol_t<Host>::door_state_changing(*this->host_(), door_state, now);

    this->learn_duration_(prev_door_state, door_state, this->move_times_(now));
    if (state_moving(door_state)) {
        this->move_started_(prev_door_state, door_state, now);
    } else if (at_rest) {
        this->move_ended_(door_state);
    }

    if (door_state == DoorState::CLOSED) {
        this->host_()->query_openings();
    }

    this->host_()->door_state = door_state;

    // A STOP stays pending while the door moves: Security+ 1.0 answers a STOP while closing by
    // reversing first, and only its second toggle stops the door. The expiry ends the wait
    if (at_rest) {
        this->door_at_rest_(door_state);
    }
}

// Duration calibration: a full move from one end to the other, with no stop or turn on the way
template <typename Host>
void DoorControl<Host>::learn_duration_(DoorState from, DoorState to, const MoveTimes& times)
{
    const bool opens = opening_or_open(to);
    if (state_moving(to)) {
        const bool seen_from_end = this->host_()->full_move_start != 0 && from == (opens ? DoorState::CLOSED : DoorState::OPEN);
        this->host_()->full_move_start = seen_from_end ? times.began_ms : -1.0f;
        return;
    }
    const bool arrived = opens ? to == DoorState::OPEN && from == DoorState::OPENING
                               : to == DoorState::CLOSED && from == DoorState::CLOSING;
    if (!arrived || this->host_()->full_move_start <= 0 || this->duration_(opens) != 0) {
        return;
    }
    auto elapsed = (times.arrived_ms - this->host_()->full_move_start) / 1000;
    const float learned = round(elapsed * 10) / 10;
    if (opens) {
        this->host_()->set_opening_duration(learned);
    } else {
        this->host_()->set_closing_duration(learned);
    }
}

// The door moves, OPENING or CLOSING
template <typename Host>
void DoorControl<Host>::move_started_(DoorState from, DoorState to, uint32_t now)
{
    const bool opens = to == DoorState::OPENING;
    // Straight from the other direction is a reversal: rebase from the position reached. Never the same
    // direction, as set_resolved_door_state() returned for an unchanged state
    const bool reversed = state_moving(from);
    if (reversed) {
        this->freeze_estimate_();
        this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
    }
    this->host_()->door_start_moving = now;
    this->host_()->door_start_position = *this->host_()->door_position;
    if (this->host_()->door_move_delta == DOOR_DELTA_UNKNOWN) {
        this->host_()->door_move_delta = (opens ? 1.0f : 0.0f) - this->host_()->door_start_position;
    }
    const float duration = this->duration_(opens);
    if (duration == 0) {
        return;
    }
    if (!this->position_measured_()) {
        this->host_()->schedule_door_position_sync();
    }
    // A move started from the wall or a remote has no command to arm this (#699); a
    // reversal keeps the query its move armed.
    // #298: a close from CLOSED keeps the read its CLOSE armed
    if (!reversed && (opens || from != DoorState::CLOSED || !this->host_()->flags_.status_read_armed)) {
        this->query_status_unless_at_(opens ? DoorState::OPEN : DoorState::CLOSED, duration);
    }
}

// The door came to rest: OPEN, CLOSED or STOPPED
template <typename Host>
void DoorControl<Host>::move_ended_(DoorState to)
{
    if (to == DoorState::STOPPED) {
        if (!this->position_measured_()) {
            this->host_()->door_position_update();
        }
        if (*this->host_()->door_position == DOOR_POSITION_UNKNOWN) {
            this->host_()->door_position = 0.5; // best guess
        }
    } else {
        this->host_()->door_position = to == DoorState::OPEN ? 1.0f : 0.0f;
    }
    this->host_()->cancel_position_sync_callbacks();
    if (to == DoorState::STOPPED) {
        this->cancel_status_read_();
    }
    protocol_t<Host>::direction_intended(*this->host_(), 0); // intent satisfied, or expired when the door stopped
    this->host_()->motor_state = MotorState::OFF;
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
    if constexpr (!protocol_t<Host>::STOP_WAIT_FROM_SEND) {
        if (pending != DoorPending::NONE) {
            this->arm_pending_expiry_(); // else door_sent_() does
        }
    }
}

// The wait for the STOP's answer: when it ends, what waits runs if the door is at rest
template <typename Host>
void DoorControl<Host>::arm_pending_expiry_()
{
    const uint32_t expiry_ms = this->stop_wait_ms_(protocol_t<Host>::STOP_ANSWER_WAIT_MS);
    if (expiry_ms == STOP_WAIT_ENDS_WITH_MOVE) {
        this->host_()->cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
        return;
    }
    this->host_()->set_timeout(TIMEOUT_DOOR_PENDING_EXPIRY, expiry_ms, [this]() { this->pending_expired_(); });
}

template <typename Host>
void DoorControl<Host>::pending_expired_()
{
    const DoorState state = *this->host_()->door_state;
    if constexpr (!protocol_t<Host>::REPORTS_STOPS) {
        // Limit switches report no stop mid-travel, so the wait always ends here: the STOP pulse
        // has settled, and the door is at rest. That runs what waited behind the STOP
        if (state_moving(state)) {
            ESP_LOGD(TAG, "No stop report on this board; the door stopped");
            this->set_resolved_door_state(DoorState::STOPPED);
        } else {
            this->door_at_rest_(state);
        }
        return;
    }
    if constexpr (protocol_t<Host>::STOP_WAIT_FROM_SEND) {
        // Past the STOP's answer window: a report at rest from before it now counts
        if (state_at_rest(state)) {
            if (protocol_t<Host>::press_unanswered(*this->host_())) {
                // A later press superseded it; left pending, nothing would time it
                ESP_LOGD(TAG, "A press went out after the STOP, dropping the pending command");
                this->clear_pending_();
            } else {
                this->door_at_rest_(state);
            }
            return;
        }
    }
    if (this->host_()->door_pending_ == DoorPending::STOP) {
        ESP_LOGD(TAG, "No stop report yet; nothing waits behind the STOP"); // a slow coast, or a missed report
    } else if (!protocol_t<Host>::turn_after_unanswered_stop(*this->host_(), this->host_()->door_pending_)) {
        ESP_LOGW(TAG, "The door did not answer the STOP, dropping the pending command");
    }
    this->host_()->door_pending_ = DoorPending::NONE;
}

template <typename Host>
void DoorControl<Host>::clear_pending_()
{
    if (this->host_()->door_pending_ != DoorPending::NONE) {
        this->host_()->door_pending_ = DoorPending::NONE;
        this->host_()->cancel_timeout(TIMEOUT_DOOR_PENDING_EXPIRY);
        protocol_t<Host>::correction_called_off(*this->host_());
    }
}

template <typename Host>
void DoorControl<Host>::drop_move_()
{
    if (!protocol_t<Host>::toggle_pending(*this->host_())) {
        this->clear_pending_();
    }
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    protocol_t<Host>::direction_intended(*this->host_(), 0); // nothing left to correct
}

template <typename Host>
void DoorControl<Host>::call_off_planned_()
{
    this->supersede_unsent_();
    this->drop_move_();
}

template <typename Host>
void DoorControl<Host>::log_ignored_(DoorAction command)
{
    ESP_LOGW(TAG, "Ignoring door command %s: the opener cannot accept it now",
        command == DoorAction::UNKNOWN ? LOG_STR_ARG(LOG_STR("Move to position")) : LOG_STR_ARG(DoorAction_to_string(command)));
}

template <typename Host>
bool DoorControl<Host>::command_ignored_(DoorAction command)
{
    if (!protocol_t<Host>::door_command_blocked(*this->host_())) {
        this->show_arrived_();
        return false;
    }
    this->log_ignored_(command);
    this->call_off_planned_();
    return true;
}

// Send a STOP unless one is already on its way, then wait for the door to come to rest. next is what
// waits behind it: STOP is nothing, for a Stop the user asked for or the end of a move to a position.
// The blocked beam may rule it out, unless the user asked for it
template <typename Host>
void DoorControl<Host>::stop_then_(DoorPending next, bool asked)
{
    const bool sends_stop = this->host_()->door_pending_ == DoorPending::NONE;
    if (!asked) {
        if (sends_stop && protocol_t<Host>::own_stop_ruled_out(*this->host_())) {
            // Only calls off an earlier move's STOP: it would end the way up once the beam is clear
            this->set_pending_(DoorPending::NONE);
            return;
        }
        if (next == DoorPending::STOP) {
            this->position_stop_sent_();
        }
    }
    // The move this STOP ends no longer has a direction to correct: a wall button may restart the
    // door either way. What waits behind the STOP sets its own when it is sent
    protocol_t<Host>::direction_intended(*this->host_(), 0);
    if (sends_stop) {
        const DoorState before = *this->host_()->door_state;
        this->door_action(DoorAction::STOP); // on dry contact without an encoder, door_press_out() records it
        if (protocol_t<Host>::stop_press_reversed(*this->host_(), before, next)) {
            return;
        }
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
        // Already moving as asked: a queued Security+ 1.0 toggle would turn it
        protocol_t<Host>::correction_dir_set(*this->host_(), next);
        this->sends_nothing_();
    }
}

// The door came to rest: run what was waiting for the STOP
template <typename Host>
void DoorControl<Host>::door_at_rest_(DoorState door_state)
{
    if (this->host_()->door_pending_ != DoorPending::NONE && protocol_t<Host>::press_unanswered(*this->host_())) {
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
            protocol_t<Host>::direction_intended(*this->host_(), -1);
            if (!protocol_t<Host>::close_after_stop(*this->host_())) {
                // As a Close from STOPPED: openers without obstruction sensors ignore CLOSE, so
                // TOGGLE, and on limit-switch boards the one button unless a close output is fitted
                this->send_close_();
            }
        }
        break;
    case DoorPending::POSITION:
        this->door_move_to_position(this->host_()->door_pending_position_);
        break;
    default:
        break;
    }
}

// The last press wins: calls off the unsent door command, held back by the closing delay or queued
template <typename Host>
typename DoorControl<Host>::CalledOff DoorControl<Host>::supersede_unsent_()
{
    const bool delayed = this->cancel_delayed_action_();
    return { this->host_()->protocol_.cancel_queued_door_commands(), delayed };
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
    if (!this->moving_(*this->host_()->door_state) && this->host_()->door_pending_ == DoorPending::NONE) {
        // The held-back close was the whole move: its direction goes with it
        protocol_t<Host>::direction_intended(*this->host_(), 0);
    }
    return true;
}
#endif

template <typename Host>
void DoorControl<Host>::door_open()
{
    if (this->command_blocked_(DoorAction::OPEN)) {
        return;
    }
    // then open as asked: at OPEN that sends nothing more
    const DoorAction cancelled = this->supersede_unsent_().queued;
    // Ignored by the opener while opening; behind a STOP on its way a pulse now could restart the
    // door, so open once it is at rest
    if (protocol_t<Host>::correction_goes_way(*this->host_(), DoorPending::OPEN, cancelled)
        || this->effective_state_() == DoorState::OPENING || this->host_()->door_pending_ != DoorPending::NONE) {
        this->keep_moving_(DoorPending::OPEN);
        return;
    }

    // Not when the door is already open and nothing will move
    if (*this->host_()->door_state != DoorState::OPEN) {
        protocol_t<Host>::direction_intended(*this->host_(), 1);
    }
    // The Open replaces a move to a position: its timer would send a STOP into the new move
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    if (protocol_t<Host>::multi_press(*this->host_(), DoorAction::OPEN, DoorAction::OPEN)) {
        return;
    }
    this->door_action(DoorAction::OPEN);
}

template <typename Host>
DoorAction DoorControl<Host>::close_action_()
{
    // ROW openers without obstruction sensors ignore explicit CLOSE commands.
    // As a compromise, when STOPPED we fallback to TOGGLE. The GDO will typically
    // reverse its last direction, so we cannot guarantee it will actually
    // close instead of opening, but it is better than silently failing.
    // A fitted close output (dry contact) closes the door whatever it did last
    if (this->host_()->protocol_.closes_without_sensors()) {
        return DoorAction::CLOSE;
    }
    return this->host_()->flags_.obstruction_sensor_detected ? DoorAction::CLOSE : DoorAction::TOGGLE;
}

template <typename Host>
void DoorControl<Host>::door_close()
{
    if (this->command_blocked_(DoorAction::CLOSE)) {
        return;
    }
    const DoorAction cancelled = this->supersede_unsent_().queued;
    const DoorState state = this->effective_state_();
    if (protocol_t<Host>::correction_goes_way(*this->host_(), DoorPending::CLOSE, cancelled) || state == DoorState::CLOSING) {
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

    // The Close replaces a move to a position, as in door_open(). Not at CLOSED, where dry contact sends
    // no Close: a move that has just started from there keeps its STOP
    if (state != DoorState::CLOSED) {
        this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    }
    const DoorAction close_action = this->close_action_();
    const bool use_toggle = close_action == DoorAction::TOGGLE;
    if (!use_toggle || *this->host_()->door_state == DoorState::OPEN || *this->host_()->door_state == DoorState::STOPPED) {
        if (use_toggle) {
            ESP_LOGD(TAG, "No obstruction sensors detected. Close using TOGGLE.");
        }
        if (protocol_t<Host>::multi_press(*this->host_(), DoorAction::CLOSE, close_action)) {
            return;
        }
        // Not when the door is already closed and nothing will move
        if (*this->host_()->door_state != DoorState::CLOSED) {
            protocol_t<Host>::direction_intended(*this->host_(), -1);
        }
        this->send_close_();
    }
}

// A protocol that picks a Close's TOGGLE fallback as it goes out (Security+ 2.0, door_press_due())
// is given the CLOSE
template <typename Host>
void DoorControl<Host>::send_close_()
{
    if constexpr (protocol_t<Host>::CLOSE_FALLBACK_AS_SENT) {
        this->door_action(DoorAction::CLOSE);
    } else {
        this->door_action(this->close_action_());
    }
}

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
    if (this->command_blocked_(DoorAction::STOP)) {
        return;
    }
    const bool cancelled = this->supersede_unsent_().any();
    // A STOP on its way means the door moves, even while its state still reads at rest (a
    // correction caught early): the Stop then replaces what waited behind it. On a limit-switch
    // board a door that settled to STOPPED gets no second pulse, which would restart it; a door
    // restarted by a remote is not seen, and a Toggle stops it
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
    this->stop_then_(DoorPending::STOP, true);
}

template <typename Host>
void DoorControl<Host>::door_command_removed(DoorAction removed)
{
    this->host_()->flags_.move_to_position = false;
    if (removed == DoorAction::STOP) {
        // A STOP that never goes out is never answered: what waits behind it goes with it. Any
        // other press records nothing until it goes out, so a STOP sent before it still counts
        this->clear_pending_();
        this->stop_called_off_();
    }
}

template <typename Host>
void DoorControl<Host>::arm_position_stop_(uint32_t after_ms, uint8_t waits)
{
    this->host_()->set_timeout(TIMEOUT_MOVE_TO_POSITION, after_ms, [this, waits] {
        if (this->command_blocked_(DoorAction::STOP)) {
            return;
        }
        if (protocol_t<Host>::stop_starts_door(*this->host_())) {
            // A short move's STOP can be due before the door shows that it left. Not once it has arrived,
            // which ended the move
            if (waits != 0 && this->host_()->door_move_delta != DOOR_DELTA_UNKNOWN) {
                this->arm_position_stop_(POSITION_STOP_WAIT_MS, waits - 1);
            } else {
                protocol_t<Host>::direction_intended(*this->host_(), 0); // the move is given up
            }
            return;
        }
        this->stop_then_(DoorPending::STOP);
    });
}

// A door command went out: its timers start now, after any closing delay or busy line. Not pressed:
// the door already does what it asks
template <typename Host>
void DoorControl<Host>::door_sent_(DoorAction action, bool pressed)
{
    if constexpr (protocol_t<Host>::STOP_WAIT_FROM_SEND) {
        if (action == DoorAction::STOP && this->host_()->door_pending_ != DoorPending::NONE) {
            this->arm_pending_expiry_();
        }
    }
    if (pressed) {
        this->press_sent_(action);
    }
    if (this->host_()->flags_.move_to_position) {
        this->host_()->flags_.move_to_position = false;
        const float delta = this->host_()->door_pending_position_ - *this->host_()->door_position;
        this->host_()->door_move_delta = delta;
        this->arm_position_stop_(this->move_ms_(delta), POSITION_STOP_WAITS);
        return;
    }
    const bool opens = action == DoorAction::OPEN;
    if (!opens && action != DoorAction::CLOSE) {
        return;
    }
    const DoorState end = opens ? DoorState::OPEN : DoorState::CLOSED;
    // With no duration learned there is no deadline: a long first move is not cut short (#194)
    const float after_s = *this->host_()->door_state == end ? AT_END_STATUS_READ_S
                                                            : this->duration_(opens);
    if (after_s > 0) {
        this->query_status_unless_at_(end, after_s);
    }
}

template <typename Host>
void DoorControl<Host>::door_toggle()
{
    if (this->command_blocked_(DoorAction::TOGGLE)) {
        return;
    }
    // A second press calls the first off; at CLOSED a held-back Toggle opens the door
    const CalledOff called_off = this->supersede_unsent_();
    if (called_off.queued == DoorAction::TOGGLE
        || (called_off.delayed && *this->host_()->door_state != DoorState::CLOSED)) {
        return;
    }
    this->drop_move_(); // the opener picks the direction of a toggle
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
    this->host_()->protocol_.door_action(action);
    // The protocol calls door_sent_() itself once the press goes out
    if constexpr (!protocol_t<Host>::REPORTS_PRESS_SENT) {
        this->door_sent_(action);
    }
}

// The door state, or the direction of a press not yet answered: a Stop right after an Open stops it
template <typename Host>
DoorState DoorControl<Host>::effective_state_()
{
    return protocol_t<Host>::door_state_ahead(*this->host_());
}

template <typename Host>
bool DoorControl<Host>::moving_(DoorState state)
{
    // An unanswered Toggle moves the door one way or the other (effective_state_())
    if (state_moving(state)
        || (state == DoorState::UNKNOWN && protocol_t<Host>::press_unanswered(*this->host_()))) {
        return true;
    }
    return this->move_starting_();
}

// How long a move by delta (a share of the travel, signed) takes, in ms; 0 with no duration learned
template <typename Host>
float DoorControl<Host>::move_ms_(float delta)
{
    return 1000 * std::abs(delta) * this->duration_(delta > 0);
}

template <typename Host>
void DoorControl<Host>::door_move_to_position(float position)
{
    if (this->command_blocked_(DoorAction::UNKNOWN)) {
        return;
    }
    // The move replaces what was not sent yet; a position close is held back again
    this->supersede_unsent_();
    const float delta = position - *this->host_()->door_position;
    const DoorState state = this->effective_state_();
    const float operation_time = this->move_ms_(delta); // 0 with a way to go: no duration is known
    // There, or so near that its STOP would go out before the opener has taken the move, and the door
    // would run to the end
    const bool there = delta == 0 || (operation_time > 0 && operation_time < MIN_POSITION_MOVE_MS);
    // Moving, or a STOP on its way: stop first, then move. An unanswered press the same way goes out
    // again instead, on a board where a report would have answered it
    const bool again = protocol_t<Host>::REPORTS_STOPS && !there && state != *this->host_()->door_state && state == (delta > 0 ? DoorState::OPENING : DoorState::CLOSING);
    if ((this->moving_(state) && !again) || this->host_()->door_pending_ != DoorPending::NONE) {
        this->host_()->door_pending_position_ = position;
        this->stop_then_(DoorPending::POSITION);
        return;
    }

    if (there) {
        ESP_LOGD(TAG, "Door is already at position %.2f", position);
        this->sends_nothing_();
        return;
    }

    if (operation_time == 0) {
        ESP_LOGW(TAG, "I don't know duration, ignoring move to position");
        return;
    }

    if (protocol_t<Host>::move_press_reverses(*this->host_(), delta, position)) {
        return;
    }

    ESP_LOGD(TAG, "Moving to position %.2f in %.1fs", position,
        operation_time / 1000.0);

    // This calls door_action() itself, not door_open() or door_close(), which would set it
    protocol_t<Host>::direction_intended(*this->host_(), delta > 0 ? 1 : -1);
    // Its STOP is timed when the command goes out (door_sent_()); an earlier move's goes
    this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
    this->host_()->door_pending_position_ = position;
    this->host_()->flags_.move_to_position = true;
    this->door_action(delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE);
}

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
    this->host_()->obstruction_state = protocol_t<Host>::pin_obstruction_state(*this->host_(), obstructed);
}

// The position between the ends, estimated from the time a move takes
template <typename Host>
void DoorControl<Host>::schedule_door_position_sync()
{
    ESP_LOG1(
        TAG,
        "Position sync: delta %f, start %f at %" PRIu32,
        this->host_()->door_move_delta, this->host_()->door_start_position,
        this->host_()->door_start_moving);
    const float duration = this->duration_(this->host_()->door_move_delta > 0);
    if (duration == 0) {
        return;
    }
    this->host_()->position_sync_remaining_ = std::max(static_cast<uint16_t>(1000 * duration / POSITION_SYNC_MS),
        static_cast<uint16_t>(1));
    this->host_()->set_interval(INTERVAL_POSITION_SYNC, POSITION_SYNC_MS,
        [this]() {
            this->door_position_update();
            if (--this->host_()->position_sync_remaining_ == 0) {
                this->host_()->cancel_interval(INTERVAL_POSITION_SYNC);
            }
        });
}

template <typename Host>
void DoorControl<Host>::door_position_update()
{
    if (this->host_()->door_start_moving == 0 || this->host_()->door_start_position == DOOR_POSITION_UNKNOWN || this->host_()->door_move_delta == DOOR_DELTA_UNKNOWN
        || this->host_()->door_move_delta == 0) { // at the end it moves to: nothing to count
        return;
    }
    auto now = millis();
    const float duration = this->host_()->door_move_delta > 0 ? this->duration_(true) : -this->duration_(false);
    if (duration == 0) {
        return;
    }
    auto position = this->host_()->door_start_position + (now - this->host_()->door_start_moving) / (1000 * duration);
    ESP_LOG1(TAG, "Position update: %f", position);
    this->host_()->door_position = clamp(position, 0.0f, 1.0f);
}

template <typename Host>
void DoorControl<Host>::set_opening_duration(float duration)
{
    ESP_LOGD(TAG, "Set opening duration: %.1fs", duration);
    this->host_()->opening_duration = duration;
}

template <typename Host>
void DoorControl<Host>::set_closing_duration(float duration)
{
    ESP_LOGD(TAG, "Set closing duration: %.1fs", duration);
    this->host_()->closing_duration = duration;
}

template <typename Host>
void DoorControl<Host>::cancel_position_sync_callbacks()
{
    if (this->host_()->door_start_moving != 0) {
        ESP_LOGD(TAG, "Cancelling position callbacks");
        this->host_()->cancel_timeout(TIMEOUT_MOVE_TO_POSITION);
        this->host_()->cancel_interval(INTERVAL_POSITION_SYNC);

        this->host_()->door_start_moving = 0;
        this->host_()->door_start_position = DOOR_POSITION_UNKNOWN;
        this->host_()->door_move_delta = DOOR_DELTA_UNKNOWN;
        // The encoder's intended direction is not cleared here: this also runs when a move turns
        // around or a press stops it (freeze_estimate_()), and the command behind that keeps its direction. It ends
        // with the move, in set_resolved_door_state() at rest or check_encoder_stopped()
    }
}

} // namespace esphome::ratgdo

#endif // RATGDO_DOOR_CONTROL_IMPL
