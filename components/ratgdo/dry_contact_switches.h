#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "door_control.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// What DryContactDoor knows of the door on a board without an encoder: the limit switches show the ends,
// and between them only the presses sent say where the door goes, as nothing shows what a press does.
// DryContactEncoder (dry_contact_encoder.h) has the same functions for a board with one. A base of
// DryContactDoor, whose DoorControl hooks the public functions are. The definitions are in
// dry_contact_switches_impl.h, compiled with DoorControl's by door_control.cpp
class DryContactSwitches {
 public:
  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = false;
  // Limit switches report only the ends
  static constexpr bool REPORTS_STOPS = false;
  // The way a press sends it, before its limit switch shows that
  template<typename Door> static DoorState door_state_ahead(Door &door) { return door_motion(door); }
  // The press is planned from the last state
  template<typename Door> static bool multi_press(Door &door, DoorAction command, DoorAction press);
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
  template<typename Door> static bool stop_starts_door(Door &door) { return state_at_end(*door.door_state); }
  // No encoder shows a door that goes the wrong way
  template<typename Door> static void direction_intended(Door &, int8_t) {}
  template<typename Door> static void correction_dir_set(Door &, DoorPending) {}
  template<typename Door> static constexpr bool correction_goes_way(Door &, DoorPending, DoorAction) { return false; }
  template<typename Door> static void correction_called_off(Door &) {}
  template<typename Door> static void correct_direction(Door &, DoorState) {}
  template<typename Door> static constexpr bool close_after_stop(Door &) { return false; }
  template<typename Door> static inline bool ESPHOME_ALWAYS_INLINE toggle_pending(Door &door);
  // The direction the door stopped from: the next press reverses it (state_after_press())
  template<typename Door>
  static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door &door, DoorState state, uint32_t) {
    const DoorState from = *door.door_state;
    door.protocol_.leaving_ = false;
    if (state == DoorState::STOPPED && state_moving(from)) {
      door.protocol_.stopped_from_ = from;
    }
  }

 protected:
  // What DryContactDoor asks, or tells it (DryContactSource, dry_contact_door.h)
  // A press at an end, which the state still shows, says the way
  template<typename Door> static DoorState door_motion(Door &door) {
    const DoorState state = *door.door_state;
    if (door.protocol_.leaving_) {
      return state == DoorState::OPEN ? DoorState::CLOSING : DoorState::OPENING;
    }
    return state;
  }
  // No longer once a press that stops it has gone out (press_going_out() froze the estimate), though it
  // reads CLOSING until that settles: the press also halts a reversal
  template<typename Door> static bool is_closing(Door &door) {
    return *door.door_state == DoorState::CLOSING && door.door_start_moving != 0;
  }
  template<typename Door> static bool came_down(Door &door) {
    return door.protocol_.stopped_from_ == DoorState::CLOSING;
  }
  // While the beam break that reported the reversal holds (reversal_begins())
  template<typename Door> static bool may_still_close(Door &door, DoorState motion) {
    return motion == DoorState::OPENING && door.protocol_.hold_left_ms_ != 0;
  }
  // By the limit switches: the state can be STOPPED while a switch is still on. Not while a press has just
  // sent the door away from the limit it still shows: an Open then turns or stops the closing door. The other
  // way, DoorControl sends a STOP before the Close
  template<typename Door> static bool at_end(Door &door, DoorAction action) {
    const DoorState end = door.protocol_.leaving_ ? DoorState::UNKNOWN : door.protocol_.at_limit_;
    return (action == DoorAction::OPEN && end == DoorState::OPEN) ||
           (action == DoorAction::CLOSE && end == DoorState::CLOSED);
  }
  template<typename Door> static void limit_read(Door &door, bool open, bool reached) {
    if (reached && door.protocol_.waiting_ == DoorAction::STOP) {
      // The door is at rest there, and a Stop still waiting for the press before it would start it again. A
      // command behind it stays: it runs from the limit
      door.protocol_.waiting_ = DoorAction::UNKNOWN;
    }
    const DoorState shown = door.protocol_.record_limit_(open, reached);
    if (shown != DoorState::UNKNOWN) {
      door.received(shown);
    }
    // The switch can release after the press that stopped the door went out. That report has just started a
    // position estimate, which is ended here
    if (door.door_pending_ != DoorPending::NONE && door.protocol_.waiting_ != DoorAction::STOP) {
      door.cancel_position_sync_callbacks();
    }
  }
  template<typename Door> static inline void ESPHOME_ALWAYS_INLINE press_going_out(Door &door, DoorAction action);
  // Recorded as ratgdo's own Toggle would be. A control line that loses its voltage later on (the opener
  // without power, a loose wire) reads as a press too: a stopped door then shows moving until a limit switch
  // or a press says otherwise
  template<typename Door> static void wall_press(Door &door) {
    protocol_t<Door>::door_press_out(door, DoorAction::TOGGLE);
  }
  // The limit switches only report the ends of travel: it is reported here
  template<typename Door> static void reversal_begins(Door &door) { door.received(DoorState::OPENING); }
  // Runs on timer (multi_press())
  template<typename Door> static void rerun_called_off(Door &door, uint32_t timer) { door.cancel_timeout(timer); }
  template<typename Door> static void waiting_press_called_off(Door &) {}

 private:
  // Stores what a limit switch reads and returns the door state it shows: the end reached, or the way the door
  // goes when the switch releases. UNKNOWN for a switch that was off already, as a sync can read it: that says
  // nothing new, and the door may have stopped since the release
  DoorState record_limit_(bool open, bool reached) {
    const DoorState end = open ? DoorState::OPEN : DoorState::CLOSED;
    if (reached) {
      this->at_limit_ = end;
      return end;
    }
    if (this->at_limit_ != end) {
      return DoorState::UNKNOWN;
    }
    this->at_limit_ = DoorState::UNKNOWN;
    return open ? DoorState::CLOSING : DoorState::OPENING;
  }

  // How long a door counts as moving after a press at an end: its limit switch is filtered for 500 ms
  // and releases only once the door has moved off it. If the opener missed the press, no repeat of it
  // is sent until then. Also the wait before the switches are read again for a door turned back to OPEN
  static constexpr uint32_t LEAVING_MS = 2000;

  // The way an Open (OPEN) or a Close (CLOSE or the TOGGLE fallback) asks the door to go
  static constexpr DoorState way_asked(DoorAction action) {
    return action == DoorAction::OPEN ? DoorState::OPENING : DoorState::CLOSING;
  }
  // Where a pulse sends the door, and whether it reverses a door stopped mid-travel
  template<typename Door> static DoorState state_after_press(Door &door, DoorAction action);
  template<typename Door> static bool press_reverses(Door &door, DoorAction action);
  // Out of line, not inlined into each caller
  template<typename Door> static void __attribute__((noinline)) warn_press_reverses_move(Door &door, float position);
  // A press sent the door off, away from an end it still shows or back to it. LEAVING_MS later the door
  // no longer counts as leaving, and one shown OPENING has its limit switches read again
  template<typename Door> static void wait_for_limit(Door &door);

 protected:
  // Two bytes: the small members of DryContactDoor follow them, so they cost no RAM
  // The direction a STOP ended: the next press reverses it
  DoorState stopped_from_ : 4 {DoorState::UNKNOWN};
  // A Stop, or any press, while closing reverses the door instead of stopping it. Default off; the
  // planned configuration switch makes it settable
  bool stop_reverses_while_closing_ : 1 {false};
  // A press sent the door away from the end it still shows, less than LEAVING_MS ago
  bool leaving_ : 1 {false};
  // The end whose limit switch is on, OPEN or CLOSED; UNKNOWN between them. press_going_out() clears it for a
  // door turned back to OPEN
  DoorState at_limit_{DoorState::UNKNOWN};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
