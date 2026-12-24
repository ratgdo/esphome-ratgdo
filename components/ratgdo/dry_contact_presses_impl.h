#pragma once

// DryContactDoor's code DoorControl calls: what a press does to a door with no encoder to show it
// (the multi-press Open and Close, a press that would reverse a stopped door) and the press going
// out, the opener's own reversal for an obstruction, and with an encoder the correction of a door
// that goes the wrong way. Compiled once, with DoorControl's definitions, by door_control.cpp, which
// defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard keeps them out of ESPHome's
// main.cpp).
// Door is the RATGDOComponent the press belongs to (the tests' FakeHost), reached as
// DryContactDoor is its friend.

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

// Where a pulse sends the door: OPEN or CLOSE with an output of its own goes that way; otherwise it
// is a press of the single button. A door stopped mid-travel reverses its last move, an opening
// door stops, and a closing door reverses with Stop reverses while closing on and stops otherwise
// (start_multi_press_() plans no press made while closing until the setting says which)
template <typename Host>
template <typename Door>
DoorState DryContactDoor<Host>::state_after_press_(Door& door, DoorAction action)
{
    if (door.protocol_.has_output_for(action)) {
        return action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    }
    switch (motion_(door)) {
    case DoorState::OPENING:
        return DoorState::STOPPED;
    case DoorState::CLOSING:
        return door.protocol_.stop_reverses_while_closing_ ? DoorState::OPENING : DoorState::STOPPED;
    default:
        return door.protocol_.stopped_from_ == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
    }
}

// Whether the pulse for an Open (OPEN) or a Close (CLOSE or the TOGGLE fallback) sends a door
// stopped mid-travel the other way: one button press reverses its last move
template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::press_reverses_(Door& door, DoorAction action)
{
    const DoorState wanted = action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
    return *door.door_state == DoorState::STOPPED && state_after_press_(door, action) != wanted;
}

template <typename Host>
template <typename Door>
DoorState DryContactDoor<Host>::motion_(Door& door)
{
    const DoorState state = *door.door_state;
    if constexpr (ENCODER_FITTED) {
        // One step is enough behind an Open or a Close: a STOP or a Toggle must reach a door that closes
        if (!state_moving(state) && (door.moving_(state) || door.encoder_.started_by_press())) {
            return door.encoder_.opening() ? DoorState::OPENING : DoorState::CLOSING;
        }
    } else if (door.protocol_.leaving_) {
        return state == DoorState::OPEN ? DoorState::CLOSING : DoorState::OPENING;
    }
    return state;
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::stop_starts_door(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        if (door.encoder_.moving()) {
            return false; // its first steps from the end
        }
    }
    const DoorState state = *door.door_state;
    return state == DoorState::OPEN || state == DoorState::CLOSED;
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::press_ruled_out_(Door& door, DoorAction action, bool own_stop)
{
    if (*door.obstruction_state != ObstructionState::OBSTRUCTED
        || (action == DoorAction::OPEN && door.protocol_.has_output_for(action))) {
        return false;
    }
    const DoorState motion = motion_(door);
    bool ruled_out;
    if (motion == DoorState::CLOSING) { // NOLINT(bugprone-branch-clone): two cases, one answer
        // It stops or turns the door. The opener may not do so, and holding the press back closes it
        ruled_out = action == DoorAction::CLOSE;
    } else if (action == DoorAction::STOP) {
        // It would start a door at rest. Only the user's own, which has no command behind it
        const DoorPending next = door.door_pending_;
        ruled_out = motion != DoorState::OPENING || own_stop || (next != DoorPending::NONE && next != DoorPending::STOP);
    } else if (motion == DoorState::CLOSED) {
        ruled_out = action == DoorAction::CLOSE;
    } else if (motion == DoorState::STOPPED && action == DoorAction::OPEN) {
        // The button turns the door, so it opens only where it went down last
        if constexpr (ENCODER_FITTED) {
            ruled_out = !door.encoder_.came_down();
        } else {
            ruled_out = door.protocol_.stopped_from_ != DoorState::CLOSING;
        }
    } else {
        // Except a Toggle once the opener is only assumed to have reversed the door
        // (opener_reversed_()), which may still close
        ruled_out = ENCODER_FITTED || motion != DoorState::OPENING || action != DoorAction::TOGGLE || door.protocol_.hold_left_ms_ == 0;
    }
    if (ruled_out) {
        ESP_LOGW(TAG, "Beam blocked, %s press not sent", LOG_STR_ARG(DoorAction_to_string(action)));
    }
    return ruled_out;
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::await_limit_(Door& door)
{
    door.set_timeout(scheduler_ids::TIMEOUT_DOOR_LEAVING, LEAVING_MS, [&door] {
        door.protocol_.leaving_ = false;
        if (*door.door_state == DoorState::OPENING) {
            door.sync(); // rereads the limit switches
        }
    });
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::door_press_out(Door& door, DoorAction action)
{
    if constexpr (ENCODER_FITTED) {
        // A press while the door moves with no output of its own is a press of the single button,
        // which stops the opener (or reverses it, on some): what comes next waits for it to settle
        if (action != DoorAction::STOP && door.door_pending_ == DoorPending::NONE && door.moving_(*door.door_state)
            && !door.protocol_.has_output_for(action)) {
            door.set_pending_(DoorPending::STOP); // the encoder sees where it goes
            // The press stops the door rather than moving it the named way: its coast is not a wrong way
            door.encoder_.intend(0);
        }
        door.encoder_.intent_sent();
    } else {
        // Nothing reports what the press does: record it as it goes out
        const DoorState state = motion_(door);
        bool await_limit = false;
        if ((action != DoorAction::STOP && state == DoorState::STOPPED) || door.moving_(state)) {
            const DoorState after = state_after_press_(door, action);
            const bool turned_back = door.protocol_.leaving_ && after == DoorState::OPENING;
            door.protocol_.leaving_ = false;
            if (after != DoorState::STOPPED) {
                // A pulse from a stop mid-travel starts the door again, an output of its own drives it
                // the way it names, and on some openers a press while closing reverses it: record where
                // it goes. That also starts the position estimate
                if (action == DoorAction::STOP) {
                    // A STOP that reverses the door: nothing comes to rest for a command to wait behind.
                    // Dropped first, so a command sent as the state is published sets its own
                    if (door.door_pending_ == DoorPending::POSITION) {
                        warn_press_reverses_move_(door, door.door_pending_position_);
                    }
                    door.clear_pending_();
                }
                door.set_resolved_door_state(after);
                if (turned_back) { // before the open limit's switch released
                    door.cancel_position_sync_callbacks(); // the position is still 100%: nothing to count
                    door.protocol_.limits_.open.reached = false; // a late release is no new close
                    await_limit = true; // the switch may never release
                }
            } else {
                // The press stops the moving door: freeze the estimate where it stops, so a move
                // queued behind it is timed from there; a press other than a STOP waits for rest as a
                // STOP would
                door.freeze_estimate_();
                if (action != DoorAction::STOP && door.door_pending_ == DoorPending::NONE) {
                    door.set_pending_(DoorPending::STOP);
                }
            }
        } else if (action != DoorAction::STOP && state_at_rest(state)) { // at an end
            door.protocol_.leaving_ = true;
            await_limit = true;
        }
        if (await_limit) {
            await_limit_(door);
        }
    }
    door.door_sent_(action);
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::warn_press_reverses_move_(Door&, float position)
{
    ESP_LOGW(TAG, "A press would move the door the other way; not moving to position %.2f", position);
}

// As many presses as state_after_press_() needs: when one press does not
// send the door the way asked, the press still goes out and the command runs again once the door
// has answered it. A press that stops the door is answered once the door is at rest (a STOP with
// the command pending, as a Close while opening already is); a press that reverses its last move,
// once it moves
template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::start_multi_press_(Door& door, DoorAction command, DoorAction press)
{
    const DoorState state = *door.door_state;
    if (state != DoorState::STOPPED && !door.moving_(state)) {
        return false; // at a limit, or not known yet: one press
    }
    const DoorState after = state_after_press_(door, press);
    if (after == (command == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING)) {
        return false; // one press does it
    }
    if (!door.protocol_.stop_reverses_while_closing_ && (state == DoorState::CLOSING || after == DoorState::CLOSING)) {
        // The plan needs a press while closing, which stops some openers and reverses others: one
        // press until the setting says which (issue #775)
        if (press_reverses_(door, press)) {
            ESP_LOGW(TAG, "One button press reverses the stopped door's last move: it goes the other way");
        }
        return false;
    }
    if (after == DoorState::STOPPED) {
        door.stop_then_(command == DoorAction::OPEN ? DoorPending::OPEN : DoorPending::CLOSE_AFTER_STOP);
        return true;
    }
    if (press_ruled_out_(door, press)) {
        return true; // the command is dropped: this press alone would send the door the other way
    }
    ESP_LOGD(TAG, "One press reverses the door's last move; %s again once it moves", LOG_STR_ARG(DoorAction_to_string(command)));
    door.send_action_(press);
    if (after == DoorState::OPENING && *door.door_position == 1.0f && door.duration_(false) != 0) {
        // Stopped before the open limit's switch released, the door is back there about when a STOP would
        // go out, which could start it again: the CLOSE waits for the switch instead
        door.set_pending_(DoorPending::CLOSE_AFTER_STOP);
        return true;
    }
    // A second press before the button is released reaches the opener as the same press: the
    // command runs again once the press's release has run (due at the same time, queued before
    // this) and the output has been low PRESS_RELEASE_MS, however late the loop gets to it
    door.set_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_MS, [&door, command]() {
        door.set_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_RELEASE_MS, [&door, command]() {
            after_obstruction_read_<scheduler_ids::TIMEOUT_COMMAND_RERUN>(door, command, [](Door& due, DoorAction again) {
                if (again == DoorAction::OPEN) {
                    due.door_open();
                } else {
                    due.door_close();
                }
            });
        });
    });
    return true;
}

// With an encoder, its count shows where the door goes; without one, the press is recorded as
// ratgdo's own Toggle would be
// A control line that loses its voltage later on (the opener without power, a loose wire) reads as a
// press too: without an encoder, a stopped door then shows moving until a limit switch or a press says
// otherwise
template <typename Host>
template <typename Door>
void DryContactDoor<Host>::wall_button_pressed_(Door& door)
{
    door.call_off_planned_();
    if constexpr (ENCODER_FITTED) {
        door.clear_pending_(); // this press may start the door a STOP was stopping: the next Stop must go out
    } else {
        door_press_out(door, DoorAction::TOGGLE);
    }
}

// A command waiting for a stop or to run again, a press waiting for the one before it, a move's STOP
// or a wrong-way correction would halt the reversal: all are called off. The press that holds the
// line still releases. Starts the beam break hold (beam_break())
template <typename Host>
template <typename Door>
void DryContactDoor<Host>::opener_reversed_(Door& door)
{
    door.clear_pending_();
    door.supersede_unsent_();
    door.cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
    door.protocol_.hold_left_ms_ = HOLD_MS;
    if constexpr (ENCODER_FITTED) {
        door.encoder_.intend(0); // it counts the reversal itself
        door.encoder_.intent_sent(); // nor does a press refused later bring the close back
    } else {
        // The limit switches only report the ends of travel: the reversal is reported here
        door.protocol_.door_state_ = DoorState::OPENING;
        door.received(DoorState::OPENING);
    }
}

template <typename Host>
template <typename Door>
ObstructionState DryContactDoor<Host>::pin_obstruction_state(Door& door, bool obstructed)
{
    uint8_t& blocked_ms = door.protocol_.blocked_ms_;
    if (!obstructed) {
        blocked_ms = 0;
        return ObstructionState::CLEAR;
    }
    if (blocked_ms >= REVERSAL_BREAK_MS && blocked_ms != BREAK_COUNTED) {
        blocked_ms = BREAK_COUNTED; // once for each break
        if (closing_(door)) {
            opener_reversed_(door);
        }
    }
    return ObstructionState::OBSTRUCTED;
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::correction_dir_set(Door& door, DoorPending next)
{
    if constexpr (CORRECTS_DIRECTION) {
        // The last press wins: the way it asked is the way to correct to, whatever an earlier
        // press called off left behind
        door.encoder_.intend(next == DoorPending::OPEN ? 1 : -1);
        // and the way a waiting press called off later goes back to (cancel_queued_door_commands())
        door.encoder_.intent_sent();
    }
}

// The last press wins: the correction is dropped before its STOP goes out, with its retry or a Stop
// pressed since, which counted on that STOP
template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::correction_goes_way(Door& door, DoorPending next, DoorAction cancelled)
{
    if constexpr (CORRECTS_DIRECTION) {
        // The way the door goes, as the correction saw it: the reported state may still read STOPPED
        if (door.encoder_.last_opening() != (next == DoorPending::OPEN)) {
            return false;
        }
        // The correction's STOP is still to go out: its timer armed, or the STOP queued behind a press
        // and just called off (`cancelled`), which took the retry, or a Stop pressed since, with it. A
        // STOP that went out is not called off, and what waits behind it stays: another press called
        // off then is not the STOP
        if (!door.cancel_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION) && cancelled != DoorAction::STOP) {
            return false;
        }
        door.clear_pending_();
        return true;
    }
    return false;
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::correction_called_off(Door& door)
{
    if constexpr (CORRECTS_DIRECTION) {
        door.cancel_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION);
    }
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::correct_direction(Door& door, DoorState in_motion)
{
    if constexpr (CORRECTS_DIRECTION) {
        // Only once the latest step agrees with the latch: a slow door's latch can still hold the
        // last move's direction when the next move starts
        const int8_t intended = door.encoder_.intended();
        if (intended != 0 && door.encoder_.steady() && door.encoder_.calibrated()) {
            bool correct = (in_motion == DoorState::OPENING) == (intended > 0);
            if (!correct) {
                if (intended < 0 && *door.obstruction_state == ObstructionState::OBSTRUCTED) {
                    // The opener reverses a close for its blocked beam, maybe before the door reads
                    // CLOSING: no retry while it stays blocked
                    opener_reversed_(door);
                    return;
                }
                door.encoder_.intend(0); // the correction is firing
                ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
                    LOG_STR_ARG(intended > 0 ? LOG_STR("open") : LOG_STR("close")),
                    LOG_STR_ARG(in_motion == DoorState::OPENING ? LOG_STR("opening") : LOG_STR("closing")));
                // Cancelled with the pending command (a Toggle): it would restart the door the
                // Toggle stopped. A Stop, Open or Close replaces the retry and counts on this STOP
                door.set_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION, 500, [&door] { door.door_action(DoorAction::STOP); });
                // Cancel the door_open/door_close query-state safety timer so it
                // doesn't fire a spurious OPEN/CLOSED state after the correction cycle.
                door.cancel_status_read_();
                // Retry once the encoder reports the door stopped
                door.set_pending_(intended > 0 ? DoorPending::RETRY_OPEN : DoorPending::RETRY_CLOSE);
            }
            // If correct direction: do NOT clear the intent here.
            // It stays set so a mid-travel reversal (confirmed after
            // EncoderTracker::REVERSAL_STEPS opposite ticks) can still trigger
            // the correction. check_encoder_stopped() clears it when the move ends.
        }
    }
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::close_after_stop(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        door.door_action(DoorAction::CLOSE);
        return true;
    }
    return false;
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::toggle_pending(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        // A STOP pending here went out (door_toggle() called off one unsent): the door still comes to
        // rest, and a later press called off this Toggle waits for that
        if (door.door_pending_ != DoorPending::STOP) {
            door.clear_pending_();
        }
    } else {
        // A STOP pulse has gone out and the door is stopping: the toggle is a press on a stopped
        // door, which reverses its last move
        const DoorState moving = *door.door_state;
        const bool settling = door.door_pending_ != DoorPending::NONE && state_moving(moving);
        door.clear_pending_();
        if (settling) {
            door.set_resolved_door_state(DoorState::STOPPED);
        }
    }
    return true;
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_PRESSES_IMPL
