#pragma once

// DryContactDoor's code DoorControl calls: what a press does to a door with no encoder to show it
// (the multi-press Open and Close, a press that would reverse a stopped door) and the press going
// out, and with an encoder the correction of a door that goes the wrong way. Compiled once, with
// DoorControl's definitions, by ratgdo.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies
// TAG (the guard keeps them out of ESPHome's main.cpp). The functions that log come after line 95: a
// log line number above it keeps the long encoding it had in door_control_impl.h.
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

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::stop_wait_on_encoder(Door& door, uint32_t& expiry_ms)
{
    if constexpr (ENCODER_FITTED) {
        if (door.encoder_sensor_ != nullptr) {
            if (door.door_pending_ != DoorPending::STOP && door.enc_travel_dir_ != 0) {
                // The stopped watchdog always ends a move, however long the door coasts. With no move
                // under way (the opener ignored the command) nothing will fire it: keep the expiry
                door.cancel_timeout(scheduler_ids::TIMEOUT_DOOR_PENDING_EXPIRY);
                return true;
            }
            // Not re-armed by later steps: a door restarted from the wall can be stopped again
            expiry_ms += door.encoder_stopped_ms_();
        }
    }
    return false;
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::correction_dir_set(Door& door, DoorPending next)
{
    if constexpr (CORRECTS_DIRECTION) {
        // The last press wins: the way it asked is the way to correct to, whatever an earlier
        // press called off left behind
        door.enc_intended_dir_ = next == DoorPending::OPEN ? 1 : -1;
        // and the way a waiting press called off later goes back to (door_command_removed())
        door.flags_.enc_sent_dir = door.enc_intended_dir_;
    }
}

// An Open or Close while the wrong-direction correction waits to stop the door going the way it
// asks: the last press wins, so the correction is dropped before its STOP goes out, with its retry
// or a Stop pressed since, which counted on that STOP. `cancelled` is what the press called off
// unsent (supersede_unsent_())
template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::correction_goes_way(Door& door, DoorPending next, DoorAction cancelled)
{
    if constexpr (CORRECTS_DIRECTION) {
        // The way the door goes, as the correction saw it: the reported state may still read STOPPED
        const int8_t dir = door.enc_travel_dir_ != 0 ? door.enc_travel_dir_ : door.enc_last_dir_;
        const bool opening = (dir > 0) != door.flags_.reverse_encoder;
        if (opening != (next == DoorPending::OPEN)) {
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
void DryContactDoor<Host>::correct_direction(Door& door, DoorState in_motion, int8_t effective_dir, bool calibrated)
{
    if constexpr (CORRECTS_DIRECTION) {
        // Only once the latest step agrees with the latch: a slow door's latch can still hold the
        // last move's direction when the next move starts
        if (calibrated && door.enc_intended_dir_ != 0 && door.enc_last_dir_ == effective_dir) {
            bool correct = (in_motion == DoorState::OPENING) == (door.enc_intended_dir_ > 0);
            if (!correct) {
                int8_t intended = door.enc_intended_dir_;
                door.enc_intended_dir_ = 0; // the correction is firing
                ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
                    intended > 0 ? "open" : "close",
                    in_motion == DoorState::OPENING ? "opening" : "closing");
                // Cancelled with the pending command (a Toggle): it would restart the door the
                // Toggle stopped. A Stop, Open or Close replaces the retry and counts on this STOP
                door.set_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION, 500, [&door] { door.door_action(DoorAction::STOP); });
                // Cancel the door_open/door_close query-state safety timer so it
                // doesn't fire a spurious OPEN/CLOSED state after the correction cycle.
                door.cancel_status_read_();
                // Retry once the encoder reports the door stopped
                door.set_pending_(intended > 0 ? DoorPending::RETRY_OPEN : DoorPending::RETRY_CLOSE);
            }
            // If correct direction: do NOT clear enc_intended_dir_ here.
            // It stays set so a mid-travel reversal (confirmed after
            // ENC_DIRECTION_CHANGE_THRESHOLD opposite ticks) can still trigger
            // the correction. check_encoder_stopped() clears it when the move ends.
        }
    }
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::press_called_off_moving(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        // (Any pending action went with clear_pending_() above.) The press called off set its own
        // direction: the door goes the way the last press sent it, so a correction never retries a
        // press that did not go out
        door.enc_intended_dir_ = door.flags_.enc_sent_dir;
    }
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::close_after_stop(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        door.door_action(DoorAction::CLOSE); // the same button pulse as a toggle
        return true;
    }
    return false;
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::encoder_move_started(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        if (door.door_pending_ != DoorPending::NONE && door.door_pending_ != DoorPending::STOP) {
            // A command queued while the door was at rest kept a bounded expiry; now that the door
            // moves (a STOP pulse can start a resting door), the stopped watchdog ends the move
            door.cancel_timeout(scheduler_ids::TIMEOUT_DOOR_PENDING_EXPIRY);
        }
    }
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::encoder_stopped(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        // The door is at rest, however it stopped (the wall button, even in a move's first steps): a
        // move's timer would now restart it. A move queued behind a STOP arms its own below
        door.cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
    }
}

template <typename Host>
template <typename Door>
void DryContactDoor<Host>::encoder_state_first(Door& door, DoorState state)
{
    if constexpr (ENCODER_FITTED) {
        // The end a calibration finished at is what sync() derives at a calibrated boot, so a
        // step from it waits PROTOCOL_STALE_MS for more motion as it does after that boot
        if (door.at_rest_(state) && door.encoder_calibrated_()) {
            door.protocol_door_state_ = state;
        }
    }
}

template <typename Host>
template <typename Door>
uint32_t DryContactDoor<Host>::move_arrived_ms(Door& door, uint32_t now)
{
    if constexpr (ENCODER_FITTED) {
        // The encoder reports an end when its stopped watchdog fires; the door got there at its last step
        return door.encoder_sensor_ != nullptr ? door.enc_last_step_ms_ : now;
    } else {
        return now;
    }
}

template <typename Host>
template <typename Door>
uint32_t DryContactDoor<Host>::move_started_ms(Door& door, uint32_t now)
{
    if constexpr (ENCODER_FITTED) {
        // and started at its first step, half a second before the motion is reported
        return door.encoder_motion_onset_ms_ != 0 ? door.encoder_motion_onset_ms_ : now;
    } else {
        return now;
    }
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::move_first_steps([[maybe_unused]] Door& door)
{
#ifdef RATGDO_USE_ENCODER // ENC_STOPPED_WATCHDOG_MS is declared on encoder builds only
    // A move's first steps, before the door reads moving: two steps the same way, not a
    // one-step wobble at an end
    return door.enc_travel_dir_ != 0 && millis() - door.enc_last_step_ms_ < ENC_STOPPED_WATCHDOG_MS
        && door.enc_move_gaps_ != 0 && door.enc_last_dir_ == door.enc_travel_dir_;
#else
    return false;
#endif
}

template <typename Host>
template <typename Door>
bool DryContactDoor<Host>::toggle_pending(Door& door)
{
    if constexpr (ENCODER_FITTED) {
        // A STOP pending here went out (one unsent was called off above): the door still comes to
        // rest, and a later press called off this Toggle waits for that
        if (door.door_pending_ != DoorPending::STOP) {
            door.clear_pending_();
        }
    } else {
        // A STOP pulse has gone out and the door is stopping: the toggle is a press on a stopped
        // door, which reverses its last move
        const DoorState moving = *door.door_state;
        const bool settling = door.door_pending_ != DoorPending::NONE && (moving == DoorState::OPENING || moving == DoorState::CLOSING);
        door.clear_pending_();
        if (settling) {
            door.stopped_from_ = moving;
            door.set_resolved_door_state(DoorState::STOPPED);
        }
    }
    return true;
}

} // namespace esphome::ratgdo::dry_contact

#endif // RATGDO_DRY_CONTACT_PRESSES_IMPL
