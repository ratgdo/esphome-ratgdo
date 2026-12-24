#pragma once

// Secplus2Door's code DoorControl calls: the door press about to go out, the press sent (DoorPressSent,
// secplus_press.h, tells whether a report answered it), whether the door was seen leaving CLOSED, and
// the status read when a report may be lost.
// DoorControl asks it through the hooks in secplus2_door.h; these definitions are
// compiled once, with DoorControl's, by door_control.cpp, which defines RATGDO_SECPLUS2_PRESS_IMPL and
// supplies TAG (the guard keeps them out of ESPHome's main.cpp). Door is the RATGDOComponent the
// press belongs to (the tests' FakeHost): its door state, flags_ and pending command,
// reached as Secplus2Door is its friend.

#ifdef RATGDO_SECPLUS2_PRESS_IMPL

#include "secplus2_door.h"

namespace esphome::ratgdo::secplus2 {

// The newest press unanswered goes ahead of a report from before it, a move included
template <typename Host>
template <typename Door>
DoorState Secplus2Door<Host>::door_state_ahead(Door& door)
{
    if (press_unanswered(door)) {
        return door.protocol_.door_press_.direction();
    }
    return *door.door_state;
}

template <typename Host>
template <typename Door>
void Secplus2Door<Host>::door_press_sent(Door& door, DoorAction action, uint32_t now)
{
    auto& press = door.protocol_.door_press_;
    // Where the door was headed: a press before this one, unanswered, may be moving it already
    const DoorState headed = door.effective_state_();
    // The opener's own state: a repeated STOPPED must not answer the press
    const DoorState reported = door.protocol_.door_flags_.closed_mark == ClosedMark::STOPPED_SHOWN_CLOSED ? DoorState::STOPPED : *door.door_state;
    press.sent(press_direction_(action, headed), action == DoorAction::STOP && headed == DoorState::CLOSING, reported, now);
    // The report may be lost: a door that stops halfway later would be taken for one that never left
    // CLOSED (closed_mark_shown_()). Sooner after a STOP for a closing door: an Open behind it may go out
    // as a TOGGLE (door_press_due())
    door.protocol_.read_status_in_(press.stops_close() ? CONFIRM_STOP_MS : CONFIRM_STATE_MS);
    door.door_sent_(action);
}

template <typename Host>
template <typename Door>
bool Secplus2Door<Host>::press_unanswered(Door& door)
{
    const auto& press = door.protocol_.door_press_;
    return press.unanswered() && press.sent_within(millis(), PRESS_ANSWER_WAIT_MS);
}

template <typename Host>
template <typename Door>
bool Secplus2Door<Host>::turn_after_unanswered_stop(Door& door, DoorPending next)
{
    if (next != DoorPending::OPEN || *door.door_state != DoorState::CLOSING) {
        return false;
    }
    ESP_LOGW(TAG, "STOP not answered, opening the door");
    door.send_action_(DoorAction::OPEN);
    return true;
}

template <typename Host>
template <typename Door>
bool Secplus2Door<Host>::own_stop_ruled_out(Door& door, DoorPending)
{
    // An Open sent to a closing door may be ignored: until the opener reports the turn, it is stopped
    if (*door.obstruction_state != ObstructionState::OBSTRUCTED || *door.door_state == DoorState::CLOSING
        || door.effective_state_() != DoorState::OPENING) {
        return false;
    }
    ESP_LOGW(TAG, "Beam blocked, STOP not sent");
    return true;
}

template <typename Host>
DoorState Secplus2Door<Host>::press_direction_(DoorAction action, DoorState from)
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
template <typename Door>
DoorState Secplus2Door<Host>::closed_mark_shown_(Door& door, DoorState reported)
{
    DoorState door_state = reported;
    ClosedMark mark = door.protocol_.door_flags_.closed_mark;
    // One branch for each report, though some set the same mark
    // NOLINTBEGIN(bugprone-branch-clone)
    if (door_state == DoorState::CLOSED) {
        mark = ClosedMark::CLOSED_REPORTED;
    } else if (opening_or_open(door_state) || door_state == DoorState::CLOSING) {
        mark = ClosedMark::LEFT;
    } else if (door_state == DoorState::STOPPED && mark != ClosedMark::LEFT) {
        if (encoder_off_the_bottom_(door)) {
            mark = ClosedMark::LEFT;
        } else {
            ESP_LOGD(TAG, "Door never left CLOSED, showing its STOPPED as CLOSED");
            mark = ClosedMark::STOPPED_SHOWN_CLOSED;
            door_state = DoorState::CLOSED;
        }
    } else if (mark == ClosedMark::STOPPED_SHOWN_CLOSED) {
        mark = ClosedMark::CLOSED_REPORTED; // an UNKNOWN: the state shown is no longer the STOPPED
    }
    // NOLINTEND(bugprone-branch-clone)
    door.protocol_.door_flags_.closed_mark = mark;
    return door_state;
}

template <typename Host>
template <typename Door>
DoorState Secplus2Door<Host>::door_state_received(Door& door, DoorState door_state, bool from_opener)
{
    if (from_opener) {
        door.protocol_.door_press_.reported(door_state); // a state from the encoder count is not the opener's answer
        door_state = closed_mark_shown_(door, door_state);
        encoder_direction_reported(door, door_state);
    }
    // A report from before the press, or an answer to another query, says nothing of its move
    if (!door.protocol_.door_press_.unanswered()) {
        door.cancel_timeout(TIMEOUT_DOOR_CONFIRM_STATE);
    }
    return door_state;
}

template <typename Host>
template <typename Door>
void Secplus2Door<Host>::encoder_end_inferred(Door& door, DoorState state)
{
    if (state == DoorState::OPEN || state == DoorState::CLOSED) {
        door.protocol_.read_status_in_(CONFIRM_STATE_MS);
    }
}

template <typename Host>
template <typename Door>
DoorAction Secplus2Door<Host>::door_press_due(Door& door, DoorAction action)
{
    if (action == DoorAction::OPEN) {
        const auto& press = door.protocol_.door_press_;
        return press.stops_close() && press.unanswered() && *door.door_state == DoorState::CLOSING ? DoorAction::TOGGLE : DoorAction::OPEN;
    }
    if (action != DoorAction::CLOSE) {
        return action;
    }
    // A move to a position sends a plain CLOSE, as it always has
    const bool toggle = door.close_action_() != DoorAction::CLOSE && !door.flags_.move_to_position;
    const DoorState state = *door.door_state;
    // Not at a STOPPED shown as CLOSED, where the opener opens on a CLOSE; nor a TOGGLE for a door
    // closed or closing, which would open or stop it
    if (door.protocol_.door_flags_.closed_mark == ClosedMark::STOPPED_SHOWN_CLOSED
        || (toggle && closing_or_closed(state))) {
        ESP_LOGD(TAG, "Door closed or closing, not sending the Close");
        return DoorAction::UNKNOWN;
    }
    return toggle ? DoorAction::TOGGLE : DoorAction::CLOSE;
}

template <typename Host>
template <typename Door>
void Secplus2Door<Host>::encoder_step(Door& door, int16_t steps)
{
    if constexpr (ENCODER_FITTED) {
        // The count, not the steps: a wobble or a settling step stays within a step of the closed end.
        // Only a step away from it: a door still settling after an early CLOSED has not left
        const ClosedMark mark = door.protocol_.door_flags_.closed_mark;
        const bool away_from_closed = (steps > 0) != door.encoder_.reversed();
        if (mark != ClosedMark::LEFT && away_from_closed && encoder_off_the_bottom_(door)) {
            door.protocol_.door_flags_.closed_mark = ClosedMark::LEFT;
            // Once a move is shown, the old STOPPED would end it, and with it the stop of a move to a position
            if (mark == ClosedMark::STOPPED_SHOWN_CLOSED && *door.door_state == DoorState::CLOSED) {
                // The opener's STOPPED, no longer shown as CLOSED; not a new report from it
                ESP_LOGD(TAG, "Encoder shows the door off the bottom, showing its STOPPED");
                door.received(DoorState::STOPPED, false);
            }
        }
    }
}

template <typename Host>
template <typename Door>
void Secplus2Door<Host>::encoder_direction_learned(Door& door, bool flipped)
{
    if constexpr (ENCODER_FITTED) {
        // Saved with the calibration, so the next boot knows which end is closed
        if (flipped || !door.encoder_.direction_known()) {
            door.encoder_.set_direction_known();
            door.encoder_save_();
        }
    }
}

template <typename Host>
template <typename Door>
bool Secplus2Door<Host>::encoder_off_the_bottom_(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        if (!door.encoder_.calibrated() || !door.encoder_.direction_known()) {
            return false; // not calibrated, or the closed end unknown: the opener's reports alone
        }
        return door.encoder_.steps_to_closed() > 1;
    } else {
        return false;
    }
}

} // namespace esphome::ratgdo::secplus2

#endif // RATGDO_SECPLUS2_PRESS_IMPL
