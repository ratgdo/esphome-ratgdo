#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

#ifndef ENC_DIRECTION_CORRECTION_ENABLED
#define ENC_DIRECTION_CORRECTION_ENABLED 1  // Set to 0 to disable the wrong-direction stop-and-retry logic
#endif

namespace esphome::ratgdo::dry_contact {

template<typename Host> class DryContactDoor;

// What DryContactDoor knows of the door on a board with an encoder: its count is the only source of the door's
// state, and shows where each press sends the door, so one that goes the wrong way is corrected. There are no
// limit switches. DryContactSwitches (dry_contact_switches.h) has the same functions for a board without
// one. A base of DryContactDoor, whose DoorControl hooks the public functions are. The definitions are in
// dry_contact_encoder_impl.h, compiled with DoorControl's by door_control.cpp
template<typename Host> class DryContactEncoder {
 public:
  // In DryContactDoor, as move_: the tracker (HubEncoder) knows it all
  struct Move {};

  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = true;
  // Its stopped watchdog reports a stop mid-travel
  static constexpr bool REPORTS_STOPS = true;
  template<typename Door> static DoorState door_state_ahead(Door &door) { return *door.door_state; }
  // The encoder sees where a press sends the door
  template<typename Door> static constexpr bool multi_press(Door &, DoorAction, DoorAction) { return false; }
  template<typename Door> static constexpr bool move_press_reverses(Door &, float, float) { return false; }
  template<typename Door> static constexpr bool stop_press_reversed(Door &, DoorState, DoorPending) { return false; }
  // The one button starts a door at rest: the opener missed the press, or the door has arrived
  template<typename Door> static bool stop_starts_door(Door &door) {
    if (door.encoder_.moving()) {
      return false;  // its first steps from the end
    }
    const DoorState state = *door.door_state;
    return state == DoorState::OPEN || state == DoorState::CLOSED;
  }
  // Kept for the correction below
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE direction_intended(Door &door, int8_t dir) {
    door.encoder_.intend(dir);
  }
  static constexpr bool CORRECTS_DIRECTION = ENC_DIRECTION_CORRECTION_ENABLED;
  // The wrong-direction correction: with one button the opener picks the way, so a door that goes
  // the other way from the command is stopped and the command sent again
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correction_dir_set(Door &door, DoorPending next);
  // Out of line, not inlined into each caller
  template<typename Door>
  static bool __attribute__((noinline)) correction_goes_way(Door &door, DoorPending next, DoorAction cancelled);
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correction_called_off(Door &door);
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correct_direction(Door &door, DoorState in_motion);
  // A plain CLOSE: the same button pulse as a toggle
  template<typename Door> static inline bool ESPHOME_ALWAYS_INLINE close_after_stop(Door &door) {
    door.door_action(DoorAction::CLOSE);
    return true;
  }
  // A Toggle behind a STOP is a press of its own here
  template<typename Door> static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door &door);
  template<typename Door> static void door_state_changing(Door &, DoorState, uint32_t) {}

 protected:
  // What DryContactDoor asks, or tells it
  // The door state, or the way the door has started to go before the state shows it
  template<typename Door> static DoorState door_motion(Door &door) {
    const DoorState state = *door.door_state;
    // One step is enough behind an Open or a Close: a STOP or a Toggle must reach a door that closes
    if (!state_moving(state) && (door.moving_(state) || door.encoder_.started_by_press())) {
      return door.encoder_.opening() ? DoorState::OPENING : DoorState::CLOSING;
    }
    return state;
  }
  // Whether the door closes, as far as an obstruction goes: also once the encoder has counted the opener's
  // reversal as a wrong-way start and the correction of the close waits
  template<typename Door> static bool is_closing(Door &door) {
    return *door.door_state == DoorState::CLOSING || door.door_pending_ == DoorPending::RETRY_CLOSE;
  }
  // The door, stopped mid-travel, went down last
  template<typename Door> static bool came_down(Door &door) { return door.encoder_.came_down(); }
  // The count shows a reversal: an OPENING is never only assumed
  template<typename Door> static constexpr bool may_still_close(Door &, DoorState) { return false; }
  // The door is at the end an Open or a Close (action) asks for: the calibrated state says so
  template<typename Door> static bool at_end(Door &door, DoorAction action) {
    const DoorState state = *door.door_state;
    return (action == DoorAction::OPEN && state == DoorState::OPEN) ||
           (action == DoorAction::CLOSE && state == DoorState::CLOSED);
  }
  // No limit switches
  template<typename Door> static void limit_reported(Door &) {}
  // A press goes out (door_press_out())
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE press_going_out(Door &door, DoorAction action);
  // The wall button was pressed: it may start the door a STOP was stopping, so the next Stop must go out.
  // The count shows where the door goes
  template<typename Door> static void wall_press(Door &door) { door.clear_pending_(); }
  // The opener reverses the door: the encoder counts that itself, and a press refused later does not bring
  // the close back
  template<typename Door> static void reversal_begins(Door &door) {
    door.encoder_.intend(0);
    door.encoder_.intent_sent();
  }
  // No command runs again: multi_press()
  template<uint32_t TIMER, typename Door> static void rerun_called_off(Door &) {}
  // A press that waited was called off
  template<typename Door> static void waiting_press_called_off(Door &door) {
    if (door.moving_(*door.door_state)) {
      // It set its own direction: the door goes the way the last press sent it, so a correction never
      // retries a press that did not go out
      door.encoder_.intent_called_off();
    } else {
      door.encoder_.intend(0);  // no move under way to correct
    }
  }
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
