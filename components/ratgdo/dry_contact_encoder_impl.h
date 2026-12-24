#pragma once

// Definitions of DryContactEncoder (dry_contact_encoder.h). Compiled once, with DoorControl's definitions, by
// door_control.cpp, which defines RATGDO_DRY_CONTACT_PRESSES_IMPL and supplies TAG (the guard keeps them out
// of ESPHome's main.cpp).

#ifdef RATGDO_DRY_CONTACT_PRESSES_IMPL

#include "dry_contact_door.h"

namespace esphome::ratgdo::dry_contact {

template<typename Host>
template<typename Door>
void DryContactEncoder<Host>::press_going_out(Door &door, DoorAction action) {
  // A press while the door moves with no output of its own is a press of the single button,
  // which stops the opener (or reverses it, on some): what comes next waits for it to settle
  if (action != DoorAction::STOP && door.door_pending_ == DoorPending::NONE && door.moving_(*door.door_state) &&
      !door.protocol_.has_output_for(action)) {
    door.set_pending_(DoorPending::STOP);  // the encoder sees where it goes
    // The press stops the door rather than moving it the named way: its coast is not a wrong way
    door.encoder_.intend(0);
  }
  door.encoder_.intent_sent();
}

template<typename Host>
template<typename Door>
void DryContactEncoder<Host>::correction_dir_set(Door &door, DoorPending next) {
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
template<typename Host>
template<typename Door>
bool DryContactEncoder<Host>::correction_goes_way(Door &door, DoorPending next, DoorAction cancelled) {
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

template<typename Host> template<typename Door> void DryContactEncoder<Host>::correction_called_off(Door &door) {
  if constexpr (CORRECTS_DIRECTION) {
    door.cancel_timeout(scheduler_ids::TIMEOUT_DIR_CORRECTION);
  }
}

template<typename Host>
template<typename Door>
void DryContactEncoder<Host>::correct_direction(Door &door, DoorState in_motion) {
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
          DryContactDoor<Host>::opener_reversed(door);
          return;
        }
        door.encoder_.intend(0);  // the correction is firing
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

template<typename Host> template<typename Door> bool DryContactEncoder<Host>::toggle_pending(Door &door) {
  // A STOP pending here went out (door_toggle() called off one unsent): the door still comes to
  // rest, and a later press called off this Toggle waits for that
  if (door.door_pending_ != DoorPending::STOP) {
    door.clear_pending_();
  }
  return true;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_PRESSES_IMPL
