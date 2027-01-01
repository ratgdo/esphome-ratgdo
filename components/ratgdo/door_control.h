#pragma once

#include "door_encoder.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"
#include "scheduler_ids.h"

#include <cstdint>

namespace esphome::ratgdo {

// The door commands and the door state of RATGDOComponent, split out so unit tests can build them
// against a fake host instead of ESPHome. Host is the class that derives from this one (CRTP), so
// the calls into it are resolved at compile time: RATGDOComponent on the device. The state still
// lives in Host. The definitions are in door_control_impl.h, compiled once in door_control.cpp. What the
// door encoder adds is in its base, DoorEncoder (door_encoder.h).
template<typename Host> class DoorControl : public DoorEncoder<Host> {
 public:
  // A door state from the opener, or (from_opener false) one the encoder count shows
  void received(DoorState reported, bool from_opener = true);
  void set_resolved_door_state(DoorState door_state);
  // The cover's saved position at boot
  void door_position_restored(float position) {
    if (this->host_()->door_position == DOOR_POSITION_UNKNOWN) {  // else a limit switch reported first
      this->host_()->door_position = position;                    // not news to the cover
    }
    this->position_restored_(position);
  }
  // The subscriber of door_state hears of a new position too
  void set_door_position(float position);

  // How long a full move takes, in seconds, learned or set by the number entities; 0 for unknown
  void set_opening_duration(float duration) { this->set_duration_(/* opens= */ true, duration); }
  void set_closing_duration(float duration) { this->set_duration_(/* opens= */ false, duration); }
  // The next move shown may have begun earlier: neither it nor the one under way is learned from
  void move_start_missed() { this->host_()->flags_.full_move = false; }
  // The estimate now, from door_start_position and the time since door_start_moving. False when there is
  // nothing more to estimate
  bool door_position_update();

  // An obstruction state the opener reported: shown only until the beam pin is detected
  void received(ObstructionState obstruction_state);
  // A beam pin reading; a clear one (pulses) shows the sensor is wired
  void pin_obstruction(bool obstructed);
  // One obstruction check from ObstructionInput::loop(): pulses counted over elapsed_ms, awake when
  // the sensor has not read asleep for the last ASLEEP_SETTLE_MS, and line_high reads the line when
  // no pulse came. gap_us as in ObstructionInput. Returns whether the sensor read asleep
  template<typename ReadLine>
  bool obstruction_check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, ReadLine &&line_high) {
    bool asleep = false;
    if (this->host_()->protocol_.beam_break(pulses, elapsed_ms, gap_us, awake)) {
      this->pin_obstruction(true);
    } else if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
      this->pin_obstruction(false);
    } else if (pulses == 0) {
      // no pulses: the line is steady, low while asleep, high while obstructed (once the
      // sensor has been awake ASLEEP_SETTLE_MS)
      if (!line_high()) {
        asleep = true;
      } else if (awake) {
        this->pin_obstruction(true);
      }
    }
    return asleep;
  }

  void door_toggle();
  void door_open();
  void door_close();
  void door_stop();
  // The protocol removed a door command before it went out (one that queues door commands)
  void door_command_removed(DoorAction removed);
  void door_action(DoorAction action);
  void door_move_to_position(float position);
  // The door state, an unanswered press counting ahead of the report (an Open that went out reads OPENING, so
  // a Stop right after it stops the door)
  DoorState effective_door_state();
  // DoorControl holds a door command back: waiting for an earlier press's answer or the door to stop
  bool door_command_pending() { return this->host_()->door_pending_ != DoorPending::NONE; }

 protected:
  // The parts of set_resolved_door_state(), their one caller, for a door state that differs from the one
  // before (from)
  inline void ESPHOME_ALWAYS_INLINE learn_duration_(DoorState from, DoorState to, uint32_t arrived_ms);
  inline void ESPHOME_ALWAYS_INLINE move_started_(DoorState from, DoorState to, uint32_t began_ms);
  inline void ESPHOME_ALWAYS_INLINE move_ended_(DoorState to);
  void set_pending_(DoorPending pending);
  void clear_pending_();
  // The door came to rest at door_state: runs what waited behind the STOP
  void door_at_rest_(DoorState door_state);
  void arm_pending_expiry_();
  inline void ESPHOME_ALWAYS_INLINE pending_expired_();
  // The protocol calls this for each press as it goes out, not when DoorControl asks for it: a press can wait
  // for the line or for the press before it. Security+ 1.0 also calls it, with pressed false, for a command
  // that needs no press
  void door_sent_(DoorAction action, bool pressed = true);
  void stop_then_(DoorPending next, bool asked = false);
  // The STOP that ends a move to a position goes out after_ms from now; up to waits times later while
  // the door has not left its end
  void arm_position_stop_(uint32_t after_ms, uint8_t waits = POSITION_STOP_WAITS);
  // How often it waits for a door that has not left its end yet
  static constexpr uint8_t POSITION_STOP_WAITS = 20;
  // Drops what waits behind a STOP, a move's timer and the direction to correct to
  void drop_move_();
  // Calls off what ratgdo had planned and sends nothing
  void call_off_planned_();
  // The protocol cannot send a door command now (door_command_blocked()): the newest command still
  // calls off what was planned, and is logged with its name. UNKNOWN is a move to a position. Otherwise
  // a door that has arrived is shown at its end first (show_arrived_())
  inline bool ESPHOME_ALWAYS_INLINE command_blocked_(DoorAction command) {
    if constexpr (protocol_t<Host>::BLOCKS_DOOR_COMMANDS) {
      return this->command_ignored_(command);
    }
    return false;
  }
  bool command_ignored_(DoorAction command);
  void log_ignored_(DoorAction command);
  void keep_moving_(DoorPending next);
  // The unsent door command a new one called off
  struct CalledOff {
    DoorAction queued;  // by the protocol, UNKNOWN for none
    bool delayed;       // a close or toggle the closing delay held back
    bool any() const { return this->queued != DoorAction::UNKNOWN || this->delayed; }
  };
  CalledOff supersede_unsent_();
  // A press that sends nothing: the protocol drops what an earlier press left under way
  void sends_nothing_() { this->host_()->protocol_.door_press_skipped(); }
  DoorAction close_action_();
#ifdef RATGDO_USE_CLOSING_DELAY
  bool cancel_delayed_action_();
  // Whether the closing delay holds back a close or a toggle
  bool action_delayed_() { return *this->host_()->door_action_delayed == DoorActionDelayed::YES; }
  // Whether a repeated Close leaves the countdown of the one held back running: not after the delay was changed,
  // for a move to a position, or unless the door rests at OPEN or STOPPED
  inline bool ESPHOME_ALWAYS_INLINE close_keeps_countdown_();
  // Drops the Close or the move down the closing delay holds back, if there is one
  void drop_delayed_close_();
  // Sends a press, after the closing delay if it closes or may close the door. closes: it is a Close, also as
  // its TOGGLE fallback, and may be dropped as the delay ends
  void send_or_hold_back_(DoorAction action, bool closes);
#else
  // nothing is ever held back
  bool cancel_delayed_action_() { return false; }
  bool action_delayed_() { return false; }
  bool close_keeps_countdown_() { return false; }
  void drop_delayed_close_() {}
  void send_or_hold_back_(DoorAction action, bool) { this->host_()->protocol_.door_action(action); }
#endif
  bool moving_(DoorState state);
  // A move is under way and timed. On dry contact without an encoder no longer once a press that stops the
  // door has gone out, nor when one turned it back to an open limit it had not left
  bool move_timed_() { return this->host_()->door_start_moving != 0; }
  // The move is over: no more estimates, no STOP for a position move, and no duration learned from it
  void end_timed_move_();
  // Calls off the STOP of a move to a position. True if one was timed
  bool cancel_move_stop_() { return this->host_()->cancel_timeout(scheduler_ids::TIMEOUT_MOVE_TO_POSITION); }
  // How long a full move that way takes, in seconds; 0 for unknown
  float duration_(bool opens) { return opens ? *this->host_()->opening_duration : *this->host_()->closing_duration; }
  void set_duration_(bool opens, float duration);
  float move_ms_(float delta);
  // The move to door_pending_position_ from where the door is now
  float pending_move_ms_() {
    return this->move_ms_(this->host_()->door_pending_position_ - this->host_()->door_position);
  }
  // Settle the position estimate where the door is now, and run it on no further
  inline void ESPHOME_ALWAYS_INLINE freeze_estimate_() {
    this->host_()->door_position_update();
    this->host_()->end_timed_move_();
  }
};

}  // namespace esphome::ratgdo
