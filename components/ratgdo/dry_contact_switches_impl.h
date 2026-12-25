#pragma once

// Definitions of DryContactSwitches (dry_contact_switches.h). Compiled once, with DoorControl's definitions, by
// door_control.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard keeps them out
// of ESPHome's main.cpp).

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "dry_contact_door.h"
#include "esphome/components/binary_sensor/binary_sensor.h"

namespace esphome::ratgdo::dry_contact {

// The limit switches log as dry_contact.cpp does
ESPHOME_LOG_TAG(LIMIT_TAG, "ratgdo_dry_contact");

// The callbacks capture one pointer each, which ESPHome stores without a heap allocation
template<typename Door> void DryContactSwitches::open_sensor_set(Door &door, binary_sensor::BinarySensor *sensor) {
  door.protocol_.open_sensor_ = sensor;
  sensor->add_on_state_callback([&door](bool reached) { limit_read(door, DoorState::OPEN, reached); });
}

template<typename Door> void DryContactSwitches::close_sensor_set(Door &door, binary_sensor::BinarySensor *sensor) {
  door.protocol_.close_sensor_ = sensor;
  sensor->add_on_state_callback([&door](bool reached) { limit_read(door, DoorState::CLOSED, reached); });
}

template<typename Door> void DryContactSwitches::read_limits(Door &door) {
  limit_read(door, DoorState::OPEN, door.protocol_.open_sensor_->state);
  limit_read(door, DoorState::CLOSED, door.protocol_.close_sensor_->state);
}

template<typename Door> void DryContactSwitches::limit_read(Door &door, DoorState end, bool reached) {
  ESP_LOGD(LIMIT_TAG, "Set %s limit to %d", LOG_STR_ARG(end == DoorState::OPEN ? LOG_STR("open") : LOG_STR("close")),
           reached);
  DoorState &at_limit = door.protocol_.at_limit_;
  // With both switches on, one is stuck: OPEN counts, as a press at CLOSED goes out with the beam blocked too.
  // A switch that was off already, as a sync can read it, says nothing: the door may have stopped since
  if (reached ? at_limit == DoorState::OPEN && end == DoorState::CLOSED : at_limit != end) {
    return;
  }
  at_limit = reached ? end : DoorState::UNKNOWN;
  if (reached && door.protocol_.waiting_ == DoorAction::STOP) {
    // The door is at rest there, and a Stop still waiting for the press before it would start it again. A
    // command behind it stays: it runs from the limit
    door.protocol_.waiting_ = DoorAction::UNKNOWN;
  }
  door.received(reached ? end : way_from(end));
  // The switch can release after the press that stopped the door went out. That report has just started a
  // position estimate, which is ended here
  if (door.door_pending_ != DoorPending::NONE && door.protocol_.waiting_ != DoorAction::STOP) {
    door.cancel_position_sync_callbacks();
  }
}

// Where a pulse sends the door: OPEN or CLOSE with an output of its own goes that way; otherwise it
// is a press of the single button. A door stopped mid-travel reverses its last move, an opening
// door stops, and a closing door reverses with Stop reverses while closing on and stops otherwise
// (multi_press() plans no press made while closing until the setting says which)
template<typename Door> DoorState DryContactSwitches::state_after_press(Door &door, DoorAction action) {
  if (door.protocol_.has_output_for(action)) {
    return way_asked(action);
  }
  switch (door_motion(door)) {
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
template<typename Door> bool DryContactSwitches::press_reverses(Door &door, DoorAction action) {
  return *door.door_state == DoorState::STOPPED && state_after_press(door, action) != way_asked(action);
}

template<typename Door> void DryContactSwitches::wait_for_limit(Door &door) {
  door.set_timeout(scheduler_ids::TIMEOUT_DOOR_LEAVING, LEAVING_MS, [&door] {
    door.protocol_.leaving_ = false;
    if (*door.door_state == DoorState::OPENING) {
      door.sync();  // rereads the limit switches
    }
  });
}

// Nothing reports what the press does: record it as it goes out
template<typename Door> void DryContactSwitches::press_going_out(Door &door, DoorAction action) {
  const DoorState state = door_motion(door);
  bool await_limit = false;
  if ((action != DoorAction::STOP && state == DoorState::STOPPED) || door.moving_(state)) {
    const DoorState after = state_after_press(door, action);
    await_limit = door.protocol_.leaving_ && after == DoorState::OPENING;  // turned back to the open end
    door.protocol_.leaving_ = false;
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
        door.protocol_.at_limit_ = DoorState::UNKNOWN;  // a late release is no new close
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
  } else if (action != DoorAction::STOP && state_at_end(state)) {
    door.protocol_.leaving_ = true;
    await_limit = true;
  }
  if (await_limit) {
    wait_for_limit(door);
  }
}

template<typename Door> void DryContactSwitches::warn_press_reverses_move(Door &, float position) {
  ESP_LOGW(TAG, "A press would move the door the other way; not moving to position %.2f", position);
}

// As many presses as state_after_press() needs: when one press does not
// send the door the way asked, the press still goes out and the command runs again once the door
// has answered it. A press that stops the door is answered once the door is at rest (a STOP with
// the command pending, as a Close while opening already is); a press that reverses its last move,
// once it moves
template<typename Door> bool DryContactSwitches::multi_press(Door &door, DoorAction command, DoorAction press) {
  const DoorState state = *door.door_state;
  if (state != DoorState::STOPPED && !door.moving_(state)) {
    return false;  // at a limit, or not known yet: one press
  }
  const DoorState after = state_after_press(door, press);
  if (after == way_asked(command)) {
    return false;  // one press does it
  }
  if (!door.protocol_.stop_reverses_while_closing_ && (state == DoorState::CLOSING || after == DoorState::CLOSING)) {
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
  if (protocol_t<Door>::press_ruled_out(door, press)) {
    return true;  // the command is dropped: this press alone would send the door the other way
  }
  ESP_LOGD(TAG, "One press reverses the door's last move; %s again once it moves",
           LOG_STR_ARG(DoorAction_to_string(command)));
  // Not DoorControl's door_action(): its closing delay would hold the press back past the rerun below
  door.protocol_.door_action(press);
  if (after == DoorState::OPENING && door.door_position == 1.0f && door.duration_(false) != 0) {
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
      protocol_t<Door>::template after_obstruction_read<scheduler_ids::TIMEOUT_COMMAND_RERUN>(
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

template<typename Door> bool DryContactSwitches::toggle_pending(Door &door) {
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
