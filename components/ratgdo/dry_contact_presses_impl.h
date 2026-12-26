#pragma once

// DryContactDoor's code DoorControl calls, on every board: the press going out, the presses a blocked beam
// rules out, the wall button and the opener's own reversal for an obstruction. What differs with an encoder
// is asked of DryContactSource (dry_contact_switches.h, dry_contact_encoder.h). Compiled once, with DoorControl's
// definitions, by door_control.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard
// keeps them out of ESPHome's main.cpp). Door is the RATGDOComponent the press belongs to (the tests' FakeHost),
// reached as DryContactDoor is its friend.

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "beam_rule.h"
#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template<typename Host>
template<typename Door>
bool DryContactDoor<Host>::press_ruled_out(Door &door, DoorAction action, bool own_stop) {
  if (*door.obstruction_state != ObstructionState::OBSTRUCTED ||
      (action == DoorAction::OPEN && door.protocol_.has_output_for(action))) {
    return false;
  }
  const DoorState motion = door_motion(door);
  const bool ruled_out = beam_rules_out(action, {.state = motion,
                                                 .came_down = came_down(door),
                                                 .may_still_close = may_still_close(door, motion),
                                                 .own_stop = own_stop,
                                                 .next = door.door_pending_});
  if (ruled_out) {
    ESP_LOGW(TAG, "Beam blocked, %s press not sent", LOG_STR_ARG(DoorAction_to_string(action)));
  }
  return ruled_out;
}

template<typename Host>
template<typename Door>
void DryContactDoor<Host>::door_press_out(Door &door, DoorAction action) {
  press_going_out(door, action);
  door.door_sent_(action);
}

template<typename Host> template<typename Door> void DryContactDoor<Host>::wall_button_pressed(Door &door) {
  door.call_off_planned_();
  wall_press(door);
}

// A command waiting for a stop or to run again, a press waiting for the one before it, a move's STOP
// or a wrong-way correction would halt the reversal: all are called off. The press that holds the
// line still releases. Starts the beam break hold (BeamBreaks::hold())
template<typename Host> template<typename Door> void DryContactDoor<Host>::opener_reversed(Door &door) {
  door.clear_pending_();
  door.supersede_unsent_();
  door.cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION);
  door.protocol_.beam_.hold();
  reversal_begins(door);
}

template<typename Host>
template<typename Door>
ObstructionState DryContactDoor<Host>::pin_obstruction_state(Door &door, bool obstructed) {
  BeamBreaks &beam = door.protocol_.beam_;
  if (!obstructed) {
    beam.break_over();
    return ObstructionState::CLEAR;
  }
  // Counted first: a break that began at rest is not the reversal of the next close
  const auto loss_ms = beam.estimated_loss_ms();
  if (beam.count_reversal() && is_closing(door)) {
    ESP_LOGD(TAG, "Beam reversal inferred (beam interrupted for at least ~%u ms)", static_cast<unsigned>(loss_ms));
    opener_reversed(door);
  }
  return ObstructionState::OBSTRUCTED;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_PRESSES_IMPL
