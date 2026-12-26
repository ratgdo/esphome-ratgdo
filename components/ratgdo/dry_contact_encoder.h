#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::binary_sensor {
class BinarySensor;
}

namespace esphome::ratgdo::dry_contact {

// What DryContactDoor knows of the door on a board with an encoder: its count is the source of the door's
// state, and shows where each press sends the door, so one that goes the wrong way is corrected. The YAML
// check allows no limit switches with it. DryContactSwitches (dry_contact_switches.h) has the same functions
// for a board without one. A base of DryContactDoor, whose DoorControl hooks the public functions are. The
// definitions are in dry_contact_encoder_impl.h, compiled with DoorControl's by door_control.cpp
class DryContactEncoder {
 public:
  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = true;
  // Its stopped watchdog reports a stop mid-travel
  static constexpr bool REPORTS_STOPS = true;
  // The way a press sends it, before the encoder shows that; UNKNOWN for a Toggle from mid-travel
  template<typename Door> static DoorState door_state_ahead(Door &door) {
    const DoorState state = *door.door_state;
    if (!door.encoder_.starting()) {
      return state;
    }
    const int8_t way = door.encoder_.sent();
    if (way != 0) {
      return way_for(way > 0);
    }
    return state_at_end(state) ? way_from(state) : DoorState::UNKNOWN;  // a Toggle
  }
  template<typename Door> static bool press_unanswered(Door &door) { return door.encoder_.starting(); }
  // The STOP can halt a door before its first step, so no stop follows: what waited runs once the wait ends.
  // Never while the door moves: the stopped watchdog ends that wait (stop_wait_ms_(), on_encoder_update())
  template<typename Door> static bool turn_after_unanswered_stop(Door &door, DoorPending) {
    door.door_at_rest_(*door.door_state);
    return true;
  }
  // The encoder sees where a press sends the door
  template<typename Door> static constexpr bool multi_press(Door &, DoorAction, DoorAction) { return false; }
  template<typename Door> static constexpr bool move_press_reverses(Door &, float, float) { return false; }
  template<typename Door> static constexpr bool stop_press_reversed(Door &, DoorState, DoorPending) { return false; }
  // The one button starts a door at rest: the opener missed the press, or the door has arrived
  template<typename Door> static bool stop_starts_door(Door &door) {
    return !door.encoder_.moving() && state_at_end(*door.door_state);  // moving: its first steps from the end
  }
  // Kept for the correction below
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE direction_intended(Door &door, int8_t dir) {
    door.encoder_.intend(dir);
  }
  static constexpr uint32_t CORRECTION_STOP_DELAY_MS = 500;  // from seeing the wrong direction to the STOP
  // The wrong-direction correction: with one button the opener picks the way, so a door that goes
  // the other way from the command is stopped and the command sent again
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correction_dir_set(Door &door, DoorPending next);
  // Out of line, not inlined into each caller
  template<typename Door>
  static bool __attribute__((noinline)) correction_goes_way(Door &door, DoorPending next, DoorAction cancelled);
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correction_called_off(Door &door);
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE correct_direction(Door &door, DoorState in_motion);
  template<typename Door> static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door &door);
  template<typename Door> static void door_state_changing(Door &door, DoorState, uint32_t) {
    door.encoder_.clear_starting();
  }
  // The config allows no limit switches with an encoder
  template<DoorState END, typename Door> static void limit_sensor_set(Door &, binary_sensor::BinarySensor *) {}

 protected:
  // What DryContactDoor asks, or tells it (DryContactSource, dry_contact_door.h)
  template<typename Door> static DoorState door_motion(Door &door) {
    const DoorState state = *door.door_state;
    if (door.encoder_.starting() && !door.encoder_.moving()) {
      const DoorState ahead = door_state_ahead(door);
      // After a Toggle from mid-travel: the one button reverses the last move. One not known may have been up
      return ahead == DoorState::UNKNOWN ? way_for(came_down(door)) : ahead;
    }
    // One step is enough behind a press that starts the door: a STOP or a Toggle must reach a door that closes
    if (!state_moving(state) && (door.moving_(state) || door.encoder_.started_by_press())) {
      return way_for(door.encoder_.opening());
    }
    return state;
  }
  // Also once the encoder has counted the opener's reversal as a wrong-way start and the correction of the
  // close, or of a move down, waits
  template<typename Door> static bool is_closing(Door &door) {
    return *door.door_state == DoorState::CLOSING || door.door_pending_ == DoorPending::RETRY_CLOSE ||
           (door.door_pending_ == DoorPending::RETRY_POSITION && door.door_pending_position_ < door.door_position);
  }
  template<typename Door> static bool came_down(Door &door) { return door.encoder_.came_down(); }
  // The count shows a reversal: an OPENING is never only assumed
  template<typename Door> static constexpr bool may_still_close(Door &, DoorState) { return false; }
  // The calibrated state says so, but not while a press has just sent the door away from it: an Open then turns
  // or stops the closing door
  template<typename Door> static DoorState end_shown(Door &door) {
    return door.encoder_.starting() ? DoorState::UNKNOWN : *door.door_state;
  }
  // The count shows the door
  template<typename Door> static void sync_door(Door &door) { door.encoder_sync(); }
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE press_going_out(Door &door, DoorAction action);
  // The press may start the door a STOP was stopping, so the next Stop must go out. The count shows where the
  // door goes
  template<typename Door> static void wall_press(Door &door) {
    door.clear_pending_();
    door.encoder_.clear_starting();
  }
  // The encoder counts the reversal itself, and a press refused later does not bring the close back
  template<typename Door> static void reversal_begins(Door &door) {
    door.encoder_.intend(0);
    door.encoder_.intent_sent();
  }
  // No command runs again: multi_press()
  template<typename Door> static void rerun_called_off(Door &) {}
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
