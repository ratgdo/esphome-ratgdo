#pragma once

// Definitions of DryContactEncoder (dry_contact_encoder.h). Compiled once, with DoorControl's definitions, by
// door_control.cpp, which supplies TAG.

#ifdef RATGDO_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template<typename Door> void DryContactEncoder::press_going_out(Door &door, DoorAction action) {
  const bool starting = door.encoder_.starting();
  door.encoder_.clear_starting();
  if (action == DoorAction::TOGGLE && door.door_pending_ == DoorPending::STOP && !door.encoder_.stop_missed()) {
    // The pulse before this one stopped the door, so this one starts it, and a Stop after it is no repeat. The
    // move before ends here: its end, shown later, would be taken for the new one's
    if (door.encoder_.moving()) {
      door.check_encoder_stopped();
    }
    door.clear_pending_();
  }
  int8_t way = door.encoder_.intended();
  // Behind a STOP, or as one, a press starts no move to wait for
  if (action != DoorAction::STOP && !door.door_command_pending()) {
    // The dry contact output of its own turns a door that starts the other way
    if (door.protocol_.has_output_for(action) || !(starting || door.moving_(*door.door_state))) {
      door.encoder_.press_starts();
      door.set_timeout(scheduler_ids::TIMEOUT_DOOR_LEAVING, LEAVING_MS, [&door] {
        if (door.encoder_.starting() && !door.encoder_.moving()) {
          door.encoder_.intend(0);  // the opener missed the press: a later move is not its answer
        }
        door.encoder_.clear_starting();
      });
      // Also of a correction's retry, which has no intent left: not taken for a Toggle
      if (action == DoorAction::OPEN) {
        way = 1;
      } else if (action == DoorAction::CLOSE) {
        way = -1;
      }
    } else {
      // The single button stops the opener (or reverses it, on some): what comes next waits for it to settle, and
      // the encoder sees where it goes. An Open runs again once the door is at rest, unless that is at OPEN
      door.set_pending_(action == DoorAction::OPEN ? DoorPending::OPEN : DoorPending::STOP);
      // The press stops the door rather than moving it the named way: its coast is not a wrong way
      door.encoder_.intend(0);
      way = 0;
    }
  }
  door.encoder_.way_sent(way);
}

template<typename Door> void DryContactEncoder::correction_dir_set(Door &door, DoorPending next) {
  // The last press wins: the way it asked is the way to correct to, whatever an earlier
  // press called off left behind
  door.encoder_.intend(next == DoorPending::OPEN ? 1 : -1);
  // and the way a waiting press called off later goes back to (cancel_queued_door_commands())
  door.encoder_.intent_sent();
}

// The last press wins: the correction is dropped before its STOP goes out, with its retry or a Stop
// pressed since, which counted on that STOP
template<typename Door>
bool DryContactEncoder::correction_goes_way(Door &door, DoorPending next, DoorAction cancelled) {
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

template<typename Door> void DryContactEncoder::correction_called_off(Door &door) {
  door.cancel_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION);
}

template<typename Door> void DryContactEncoder::correct_direction(Door &door, DoorState in_motion) {
  if (door.action_delayed_()) {
    return;  // its press is still to go out: someone else moves the door
  }
  int8_t intended = door.encoder_.intended();
  if (door.encoder_.stop_missed()) {
    // The press sent to stop the door did not, or started it: what waits says the way, not once the door has
    // run to the end. Once only: the correction below makes it a retry
    if (door.door_pending_ == DoorPending::OPEN) {
      intended = 1;
    } else if (door.door_pending_ == DoorPending::CLOSE) {
      intended = -1;
    }
  } else if (intended != door.encoder_.sent()) {
    return;  // its press still waits to go out: the steps are an earlier one's
  }
  // Only once the latest step agrees with the latch: a slow door's latch can still hold the
  // last move's direction when the next move starts
  if (intended == 0 || !door.encoder_.steady() || !door.encoder_.calibrated()) {
    return;
  }
  const bool wants_open = intended > 0;
  const bool opening = in_motion == DoorState::OPENING;
  if (opening == wants_open) {
    // The intent stays set, so a reversal mid-travel (confirmed after EncoderTracker::REVERSAL_STEPS
    // opposite steps) is corrected too. check_encoder_stopped() clears it when the move ends
    if (door.encoder_.stop_missed()) {
      // The press turned the door the way that waited: it does not go again once someone else stops the door,
      // and a later turn is not corrected, as it is the opener's or someone else's
      door.clear_pending_();
    }
    return;
  }
  if (!wants_open && *door.obstruction_state == ObstructionState::OBSTRUCTED) {
    // The opener reverses a close for its blocked beam, maybe before the door reads
    // CLOSING: no retry while it stays blocked
    protocol_t<Door>::opener_reversed(door);
    return;
  }
  door.encoder_.intend(0);  // the correction is firing
  ESP_LOGD(TAG, "Wrong direction detected (wanted %s, got %s); stopping to correct",
           LOG_STR_ARG(wants_open ? LOG_STR("open") : LOG_STR("close")),
           LOG_STR_ARG(opening ? LOG_STR("opening") : LOG_STR("closing")));
  // Cancelled with the pending command (a Toggle): it would restart the door the
  // Toggle stopped. A Stop, Open or Close replaces the retry and counts on this STOP
  door.set_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION, CORRECTION_STOP_DELAY_MS,
                   [&door] { door.door_action(DoorAction::STOP); });
  // Retry once the encoder reports the door stopped. The STOP of a move to a position is timed anew then
  if (door.cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION)) {
    door.set_pending_(DoorPending::RETRY_POSITION);
  } else {
    door.set_pending_(wants_open ? DoorPending::RETRY_OPEN : DoorPending::RETRY_CLOSE);
  }
}

template<typename Door> bool DryContactEncoder::toggle_pending(Door &door) {
  // The STOP a command waited behind went out (door_toggle() called off one unsent), but not that of a correction
  // still to come: the door comes to rest, and this Toggle starts it, or if called off, a later press waits for that
  if (door.door_command_pending() && !door.cancel_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION)) {
    door.set_pending_(DoorPending::STOP);
  } else {
    door.clear_pending_();
  }
  return true;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_IMPL
