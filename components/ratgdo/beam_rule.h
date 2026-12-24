#pragma once

#include "door_control.h"
#include "ratgdo_state.h"

namespace esphome::ratgdo {

// What the beam rule needs to know of the door as a press for it is about to go out
struct DoorAtPress {
  DoorState state;              // or the way it has started to go before that shows it
  bool came_down;               // the last move was down: from STOPPED, the next press opens it
  bool may_still_close{false};  // it reads OPENING only because the opener is assumed to have reversed it
  bool own_stop;                // known to be ratgdo's own STOP, like the one that ends a move to a position
  DoorPending next;             // the command waiting behind the press: its STOP is ratgdo's own too
};

// With the beam blocked, whether a press may not go out: any that could close the door, and a STOP the user did
// not ask for, unless the door closes. For the protocols whose press can turn the door either way, Security+ 1.0
// and dry contact
inline bool beam_rules_out(DoorAction action, const DoorAtPress &door) {
  if (door.state == DoorState::CLOSING) {
    // It stops or turns the door. The opener may not do so, and holding the press back closes it
    return action == DoorAction::CLOSE;
  }
  if (action == DoorAction::STOP) {
    // It would start a door at rest. Only the user's own, which has no command behind it
    return door.state != DoorState::OPENING || door.own_stop ||
           (door.next != DoorPending::NONE && door.next != DoorPending::STOP);
  }
  if (door.state == DoorState::CLOSED) {
    return action == DoorAction::CLOSE;
  }
  if (door.state == DoorState::STOPPED && action == DoorAction::OPEN) {
    return !door.came_down;
  }
  // Only a Toggle, for a door that may still close
  return action != DoorAction::TOGGLE || !door.may_still_close;
}

}  // namespace esphome::ratgdo
