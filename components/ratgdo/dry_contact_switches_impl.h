#pragma once

// Definitions of DryContactSwitches (dry_contact_switches.h). Compiled once, with DoorControl's definitions, by
// door_control.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard keeps them out
// of ESPHome's main.cpp).

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

// Where a pulse sends the door: OPEN or CLOSE with an output of its own goes that way; otherwise it
// is a press of the single button. A door stopped mid-travel reverses its last move, an opening
// door stops, and a closing door reverses with Stop reverses while closing on and stops otherwise
// (start_multi_press() plans no press made while closing until the setting says which)
template<typename Host>
template<typename Door>
DoorState DryContactSwitches<Host>::state_after_press(Door &door, DoorAction action) {
  if (door.protocol_.has_output_for(action)) {
    return action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
  }
  switch (door_motion(door)) {
    case DoorState::OPENING:
      return DoorState::STOPPED;
    case DoorState::CLOSING:
      return door.protocol_.move_.stop_reverses_while_closing ? DoorState::OPENING : DoorState::STOPPED;
    default:
      return door.protocol_.move_.stopped_from == DoorState::OPENING ? DoorState::CLOSING : DoorState::OPENING;
  }
}

// Whether the pulse for an Open (OPEN) or a Close (CLOSE or the TOGGLE fallback) sends a door
// stopped mid-travel the other way: one button press reverses its last move
template<typename Host>
template<typename Door>
bool DryContactSwitches<Host>::press_reverses(Door &door, DoorAction action) {
  const DoorState wanted = action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
  return *door.door_state == DoorState::STOPPED && state_after_press(door, action) != wanted;
}

template<typename Host> template<typename Door> void DryContactSwitches<Host>::wait_for_limit(Door &door) {
  door.set_timeout(scheduler_ids::TIMEOUT_DOOR_LEAVING, LEAVING_MS, [&door] {
    door.protocol_.move_.leaving = false;
    if (*door.door_state == DoorState::OPENING) {
      door.sync();  // rereads the limit switches
    }
  });
}

// Nothing reports what the press does: record it as it goes out
template<typename Host>
template<typename Door>
void DryContactSwitches<Host>::press_going_out(Door &door, DoorAction action) {
  const DoorState state = door_motion(door);
  bool await_limit = false;
  if ((action != DoorAction::STOP && state == DoorState::STOPPED) || door.moving_(state)) {
    const DoorState after = state_after_press(door, action);
    await_limit = door.protocol_.move_.leaving && after == DoorState::OPENING;  // turned back to the open end
    door.protocol_.move_.leaving = false;
    if (after != DoorState::STOPPED) {
      // A pulse from a stop mid-travel starts the door again, an output of its own drives it
      // the way it names, and on some openers a press while closing reverses it: record where
      // it goes. That also starts the position estimate
      if (action == DoorAction::STOP) {
        // A STOP that reverses the door: nothing comes to rest for a command to wait behind.
        // Dropped first, so a command sent as the state is published sets its own
        if (door.door_pending_ == DoorPending::POSITION) {
          warn_press_reverses_move(door, door.door_pending_position_);
        }
        door.clear_pending_();
      }
      door.set_resolved_door_state(after);
      if (await_limit) {                        // the open limit's switch has not released yet, and may never do
        door.cancel_position_sync_callbacks();  // the position is still 100%: nothing to count
        door.protocol_.limits_.open = {};       // a late release is no new close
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
  } else if (action != DoorAction::STOP && state_at_rest(state)) {  // at an end
    door.protocol_.move_.leaving = true;
    await_limit = true;
  }
  if (await_limit) {
    wait_for_limit(door);
  }
}

template<typename Host>
template<typename Door>
void DryContactSwitches<Host>::warn_press_reverses_move(Door &, float position) {
  ESP_LOGW(TAG, "A press would move the door the other way; not moving to position %.2f", position);
}

// As many presses as state_after_press() needs: when one press does not
// send the door the way asked, the press still goes out and the command runs again once the door
// has answered it. A press that stops the door is answered once the door is at rest (a STOP with
// the command pending, as a Close while opening already is); a press that reverses its last move,
// once it moves
template<typename Host>
template<typename Door>
bool DryContactSwitches<Host>::start_multi_press(Door &door, DoorAction command, DoorAction press) {
  const DoorState state = *door.door_state;
  if (state != DoorState::STOPPED && !door.moving_(state)) {
    return false;  // at a limit, or not known yet: one press
  }
  const DoorState after = state_after_press(door, press);
  if (after == (command == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING)) {
    return false;  // one press does it
  }
  if (!door.protocol_.move_.stop_reverses_while_closing &&
      (state == DoorState::CLOSING || after == DoorState::CLOSING)) {
    // The plan needs a press while closing, which stops some openers and reverses others: one
    // press until the setting says which (issue #775)
    if (press_reverses(door, press)) {
      ESP_LOGW(TAG, "One button press reverses the stopped door's last move: it goes the other way");
    }
    return false;
  }
  if (after == DoorState::STOPPED) {
    door.stop_then_(command == DoorAction::OPEN ? DoorPending::OPEN : DoorPending::CLOSE_AFTER_STOP);
    return true;
  }
  if (DryContactDoor<Host>::press_ruled_out(door, press)) {
    return true;  // the command is dropped: this press alone would send the door the other way
  }
  ESP_LOGD(TAG, "One press reverses the door's last move; %s again once it moves",
           LOG_STR_ARG(DoorAction_to_string(command)));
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
      DryContactDoor<Host>::template after_obstruction_read<scheduler_ids::TIMEOUT_COMMAND_RERUN>(
          door, command, [](Door &due, DoorAction again) {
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

template<typename Host> template<typename Door> bool DryContactSwitches<Host>::toggle_pending(Door &door) {
  // A STOP pulse has gone out and the door is stopping: the toggle is a press on a stopped
  // door, which reverses its last move
  const DoorState moving = *door.door_state;
  const bool settling = door.door_pending_ != DoorPending::NONE && state_moving(moving);
  door.clear_pending_();
  if (settling) {
    door.set_resolved_door_state(DoorState::STOPPED);
  }
  return true;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_PRESSES_IMPL
