#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::dry_contact {

template<typename Host> class DryContactDoor;

// What DryContactDoor knows of the door on a board without an encoder: the limit switches show the ends,
// and between them only the presses sent say where the door goes, as nothing shows what a press does.
// DryContactEncoder (dry_contact_encoder.h) has the same functions for a board with one. A base of
// DryContactDoor, whose DoorControl hooks the public functions are. The definitions are in
// dry_contact_switches_impl.h, compiled with DoorControl's by door_control.cpp
template<typename Host> class DryContactSwitches {
 public:
  // In DryContactDoor, as move_: bit fields, so that hold_left_ms_ there costs no RAM
  struct Move {
    // The direction a STOP ended: the next press reverses it
    DoorState stopped_from : 4 {DoorState::UNKNOWN};
    // A Stop, or any press, while closing reverses the door instead of stopping it. Default off; the
    // planned configuration switch makes it settable
    bool stop_reverses_while_closing : 1 {false};
    // A press sent the door away from the end it still shows, less than LEAVING_MS ago
    bool leaving : 1 {false};
  };

  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = false;
  // Limit switches report only the ends
  static constexpr bool REPORTS_STOPS = false;
  // The way a press sends it, before its limit switch shows that
  template<typename Door> static DoorState door_state_ahead(Door &door) { return door_motion(door); }
  // The press is planned from the last state
  template<typename Door>
  static inline bool ESPHOME_ALWAYS_INLINE multi_press(Door &door, DoorAction command, DoorAction press) {
    return start_multi_press(door, command, press);
  }
  // One button reverses a door stopped mid-travel
  template<typename Door>
  static inline bool ESPHOME_ALWAYS_INLINE move_press_reverses(Door &door, float delta, float position) {
    if (press_reverses(door, delta > 0 ? DoorAction::OPEN : DoorAction::CLOSE)) {
      warn_press_reverses_move(door, position);
      return true;
    }
    return false;
  }
  // For a STOP that went out at once: press_going_out() drops what waits behind one sent later
  template<typename Door>
  static inline bool ESPHOME_ALWAYS_INLINE stop_press_reversed(Door &door, DoorState before, DoorPending next) {
    if (*door.door_state != before) {
      if (next == DoorPending::POSITION) {
        warn_press_reverses_move(door, door.door_pending_position_);
      }
      return true;
    }
    return false;
  }
  // The one button starts a door at rest: the opener missed the press, reversed the door before its
  // limit switch released, or the door has arrived
  template<typename Door> static bool stop_starts_door(Door &door) {
    const DoorState state = *door.door_state;
    return state == DoorState::OPEN || state == DoorState::CLOSED;
  }
  // No encoder shows a door that goes the wrong way
  template<typename Door> static void direction_intended(Door &, int8_t) {}
  template<typename Door> static void correction_dir_set(Door &, DoorPending) {}
  template<typename Door> static constexpr bool correction_goes_way(Door &, DoorPending, DoorAction) { return false; }
  template<typename Door> static void correction_called_off(Door &) {}
  template<typename Door> static void correct_direction(Door &, DoorState) {}
  template<typename Door> static constexpr bool close_after_stop(Door &) { return false; }
  // A Toggle behind a STOP is a press of its own here
  template<typename Door> static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door &door);
  // The direction the door stopped from: the next press reverses it (state_after_press())
  template<typename Door>
  static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door &door, DoorState state, uint32_t) {
    const DoorState from = *door.door_state;
    door.protocol_.move_.leaving = false;
    if (state == DoorState::STOPPED && state_moving(from)) {
      door.protocol_.move_.stopped_from = from;
    }
  }

 protected:
  // What DryContactDoor asks, or tells it
  // The door state, or the way a press sent the door from an end that it still shows
  template<typename Door> static DoorState door_motion(Door &door) {
    const DoorState state = *door.door_state;
    if (door.protocol_.move_.leaving) {
      return state == DoorState::OPEN ? DoorState::CLOSING : DoorState::OPENING;
    }
    return state;
  }
  // Whether the door closes, as far as an obstruction goes: no longer once a press that stops it has gone
  // out (press_going_out() froze the estimate), though it reads CLOSING until that settles: the press also
  // halts a reversal
  template<typename Door> static bool is_closing(Door &door) {
    return *door.door_state == DoorState::CLOSING && door.door_start_moving != 0;
  }
  // The door, stopped mid-travel, went down last
  template<typename Door> static bool came_down(Door &door) {
    return door.protocol_.move_.stopped_from == DoorState::CLOSING;
  }
  // It reads OPENING (motion) only because the opener is assumed to have reversed it (reversal_begins())
  template<typename Door> static bool may_still_close(Door &door, DoorState motion) {
    return motion == DoorState::OPENING && door.protocol_.hold_left_ms_ != 0;
  }
  // The door is at the end an Open or a Close (action) asks for, by the limit switches: the state can be
  // STOPPED while a switch is still on. Not while a press has just sent the door away from the limit it still
  // shows: an Open then turns or stops the closing door. The other way, DoorControl sends a STOP before the Close
  template<typename Door> static bool at_end(Door &door, DoorAction action) {
    const auto &limits = door.protocol_.limits_;
    return !door.protocol_.move_.leaving &&
           (action == DoorAction::OPEN ? limits.open.reached : action == DoorAction::CLOSE && limits.close.reached);
  }
  // A limit switch changed and its state was reported. It can release after the press that stopped the door
  // went out. That report has just started a position estimate, which is ended here
  template<typename Door> static void limit_reported(Door &door) {
    if (door.door_pending_ != DoorPending::NONE && door.protocol_.waiting_ != DoorAction::STOP) {
      door.cancel_position_sync_callbacks();
    }
  }
  // A press goes out (door_press_out())
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE press_going_out(Door &door, DoorAction action);
  // The wall button was pressed: recorded as ratgdo's own Toggle would be.
  // A control line that loses its voltage later on (the opener without power, a loose wire) reads as a
  // press too: a stopped door then shows moving until a limit switch or a press says otherwise
  template<typename Door> static void wall_press(Door &door) {
    DryContactDoor<Host>::door_press_out(door, DoorAction::TOGGLE);
  }
  // The opener reverses the door. The limit switches only report the ends of travel: it is reported here
  template<typename Door> static void reversal_begins(Door &door) {
    door.protocol_.door_state_ = DoorState::OPENING;
    door.received(DoorState::OPENING);
  }
  // A new command came: the one waiting on TIMER to run again (start_multi_press()) goes
  template<uint32_t TIMER, typename Door> static void rerun_called_off(Door &door) { door.cancel_timeout(TIMER); }
  // A press that waited was called off
  template<typename Door> static void waiting_press_called_off(Door &) {}

 private:
  // How long a door counts as moving after a press at an end: its limit switch is filtered for 500 ms
  // and releases only once the door has moved off it. If the opener missed the press, no repeat of it
  // is sent until then. Also the wait before the switches are read again for a door turned back to OPEN
  static constexpr uint32_t LEAVING_MS = 2000;

  // Where a pulse sends the door, and whether it reverses a door stopped mid-travel
  template<typename Door> static DoorState state_after_press(Door &door, DoorAction action);
  template<typename Door> static bool press_reverses(Door &door, DoorAction action);
  template<typename Door> static bool start_multi_press(Door &door, DoorAction command, DoorAction press);
  // Out of line, not inlined into each caller
  template<typename Door> static void __attribute__((noinline)) warn_press_reverses_move(Door &door, float position);
  // A press sent the door off, away from an end it still shows or back to it. LEAVING_MS later the door
  // no longer counts as leaving, and one shown OPENING has its limit switches read again
  template<typename Door> static void wait_for_limit(Door &door);
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
