#pragma once

// DryContactDoor's code DoorControl calls, on every board: the press going out, the presses a blocked beam
// rules out, the wall button and the opener's own reversal for an obstruction. What differs with an encoder
// is asked of Source (dry_contact_switches.h, dry_contact_encoder.h). Compiled once, with DoorControl's
// definitions, by door_control.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard
// keeps them out of ESPHome's main.cpp). Door is the RATGDOComponent the press belongs to (the tests' FakeHost),
// reached as DryContactDoor is its friend.

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template<typename Host>
template<typename Door>
bool DryContactDoor<Host>::press_ruled_out(Door &door, DoorAction action, bool own_stop) {
  if (*door.obstruction_state != ObstructionState::OBSTRUCTED ||
      (action == DoorAction::OPEN && door.protocol_.has_output_for(action))) {
    return false;
  }
  const DoorState motion = Source::door_motion(door);
  bool ruled_out;
  if (motion == DoorState::CLOSING) {  // NOLINT(bugprone-branch-clone): two cases, one answer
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
    ruled_out = !Source::came_down(door);
  } else {
    // Except a Toggle once the opener is only assumed to have reversed the door
    // (opener_reversed()), which may still close
    ruled_out = action != DoorAction::TOGGLE || !Source::may_still_close(door, motion);
  }
  if (ruled_out) {
    ESP_LOGW(TAG, "Beam blocked, %s press not sent", LOG_STR_ARG(DoorAction_to_string(action)));
  }
  return ruled_out;
}

template<typename Host>
template<typename Door>
void DryContactDoor<Host>::door_press_out(Door &door, DoorAction action) {
  Source::press_going_out(door, action);
  door.door_sent_(action);
}

template<typename Host> template<typename Door> void DryContactDoor<Host>::wall_button_pressed(Door &door) {
  door.call_off_planned_();
  Source::wall_press(door);
}

// A command waiting for a stop or to run again, a press waiting for the one before it, a move's STOP
// or a wrong-way correction would halt the reversal: all are called off. The press that holds the
// line still releases. Starts the beam break hold (beam_break())
template<typename Host> template<typename Door> void DryContactDoor<Host>::opener_reversed(Door &door) {
  door.clear_pending_();
  door.supersede_unsent_();
  door.cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
  door.protocol_.hold_left_ms_ = HOLD_MS;
  Source::reversal_begins(door);
}

template<typename Host>
template<typename Door>
ObstructionState DryContactDoor<Host>::pin_obstruction_state(Door &door, bool obstructed) {
  uint8_t &blocked_ms = door.protocol_.blocked_ms_;
  if (!obstructed) {
    blocked_ms = 0;
    return ObstructionState::CLEAR;
  }
  if (blocked_ms >= REVERSAL_BREAK_MS && blocked_ms != BREAK_COUNTED) {
    blocked_ms = BREAK_COUNTED;  // once for each break
    if (Source::is_closing(door)) {
      opener_reversed(door);
    }
  }
  return ObstructionState::OBSTRUCTED;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_PRESSES_IMPL
