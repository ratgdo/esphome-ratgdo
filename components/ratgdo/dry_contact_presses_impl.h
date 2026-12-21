#pragma once

// DryContactDoor's code DoorControl calls: what a press does to a door with no encoder to show it
// (the multi-press Open and Close, a press that would reverse a stopped door) and the press going
// out. These definitions are compiled once, with DoorControl's, by ratgdo.cpp, which defines
// RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard keeps them out of ESPHome's main.cpp).
// The functions that log come last: a log line number above 95 keeps the long encoding it had in
// door_control_impl.h.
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
    switch (*door.door_state) {
    case DoorState::OPENING:
        return DoorState::STOPPED;
    case DoorState::CLOSING:
        return door.flags_.stop_reverses_while_closing ? DoorState::OPENING : DoorState::STOPPED;
    default:
        return door.stopped_from_ == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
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

// Every command calls off an Open or Close waiting to run again
template <typename Host>
template <typename Door>
void DryContactDoor<Host>::cancel_rerun_(Door& door)
{
    door.cancel_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN);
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
            door.enc_intended_dir_ = 0;
        }
        door.flags_.enc_sent_dir = door.enc_intended_dir_;
    } else {
        // Nothing reports what the press does: record it as it goes out
        const DoorState state = *door.door_state;
        if ((action != DoorAction::STOP && state == DoorState::STOPPED) || door.moving_(state)) {
            const DoorState after = state_after_press_(door, action);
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
            } else {
                // The press stops the moving door: freeze the estimate where it stops, so a move
                // queued behind it is timed from there; a press other than a STOP waits for rest as a
                // STOP would
                door.freeze_estimate_();
                if (action != DoorAction::STOP && door.door_pending_ == DoorPending::NONE) {
                    door.set_pending_(DoorPending::STOP);
                }
            }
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

// An Open or a Close sends as many presses as state_after_press_() needs: when one press does not
// send the door the way asked, the press still goes out and the command runs again once the door
// has answered it. A press that stops the door is answered once the door is at rest (a STOP with
// the command pending, as a Close while opening already is); a press that reverses its last move,
// once it moves. True when the command took more than one press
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
    if (!door.flags_.stop_reverses_while_closing && (state == DoorState::CLOSING || after == DoorState::CLOSING)) {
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
    ESP_LOGD(TAG, "One press reverses the door's last move; %s again once it moves", LOG_STR_ARG(DoorAction_to_string(command)));
    door.send_action_(press);
    // A second press before the button is released reaches the opener as the same press: the
    // command runs again once the press's release has run (due at the same time, queued before
    // this) and the output has been low PRESS_RELEASE_MS, however late the loop gets to it
    door.set_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_MS, [&door, command]() {
        door.set_timeout(scheduler_ids::TIMEOUT_COMMAND_RERUN, dry_contact::PRESS_RELEASE_MS, [&door, command]() {
            if (command == DoorAction::OPEN) {
                door.door_open();
            } else {
                door.door_close();
            }
        });
    });
    return true;
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_PRESSES_IMPL
