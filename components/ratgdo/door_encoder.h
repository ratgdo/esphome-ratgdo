#pragma once

#include "encoder_tracker.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::sensor {
class Sensor;
}

namespace esphome::ratgdo {

// The protocol's class, for its DoorControl hooks (the "DoorControl hooks" in Secplus1Door,
// Secplus2Door and DryContactDoor), named by Host. Host is not complete where DoorControl and
// DoorEncoder are declared: only their definitions use this, whose constants select code with if
// constexpr
template<typename Host> using protocol_t = typename Host::Protocol;

// The base of DoorEncoder, and so of DoorControl: Host derives from them (CRTP)
template<typename Host> class DoorHost {
 protected:
  Host *host_() { return static_cast<Host *>(this); }
};

// stop_wait_ms_()'s answer for no time to set: the wait ends with the move
static constexpr uint32_t STOP_WAIT_ENDS_WITH_MOVE = 0;

// The times of the move a door state begins or ends: when it began, and when it arrived
struct MoveTimes {
  uint32_t began_ms;
  uint32_t arrived_ms;
};

// ENCODER_FITTED: whether the board has a door encoder (RATGDO_USE_ENCODER, set by codegen), for the
// code and the protocol hooks that depend on it. DoorEncoder has two versions, chosen here and
// nowhere else, and DoorControl calls both alike: a call the other version lacks fails its build.
#ifdef RATGDO_USE_ENCODER
inline constexpr bool ENCODER_FITTED = true;

// What the door encoder shows of the door: its motion, its stops, its ends and the calibration that
// keeps them. The base of DoorControl, and like it built by unit tests against a fake host. The count
// and what follows from it are EncoderTracker's, held by Host as encoder_. The definitions are in
// door_encoder_impl.h, compiled once in door_control.cpp.
template<typename Host> class DoorEncoder : public DoorHost<Host> {
 public:
  // From the generated code, before any setup(); loads nothing
  void set_encoder_sensor(esphome::sensor::Sensor *s);
  // From the encoder sensor's setup(): loads the saved calibration
  void setup_encoder_sensor(esphome::sensor::Sensor *s);
  void encoder_received(DoorState door_state);
  void reset_encoder_calibration();
  // The encoder's new count, which differs from the last one
  void on_encoder_update(int16_t raw);
  void check_encoder_stopped();
  void recalculate_encoder_state();
  // After boot, where the encoder is the only source of the door's state (dry contact): shows the saved count
  // and the state it gives
  void encoder_sync();
  // For the generated code, with a manually operated binary sensor
  void set_manually_operated_state_publisher(void (*fn)(ManuallyOperatedState));
  // The saved calibration (RATGDOEncoderSettings), loaded at boot. On Security+ 2.0, with both
  // ends and the direction known, a STOPPED at the closed end is shown CLOSED, as after a CLOSED,
  // since an opener stopped at the limit before the restart answers so
  // Inlined at its one call, which knows how the packed settings are aligned
  inline void ESPHOME_ALWAYS_INLINE encoder_calibration_loaded(const RATGDOEncoderSettings &saved);

 protected:
  // From the hub's loop(): the steps the pins counted
  void encoder_loop_(uint32_t now) {
    const int16_t steps = this->host_()->encoder_input_.take_steps(now);
    if (steps != 0) {
      this->on_encoder_update(this->host_()->encoder_.count() + steps);
    }
  }

  // What DoorControl asks, or tells it
  // The opener reports a move further into the end the door rests at, which it cannot make: some
  // openers keep reporting CLOSING after CLOSED (#680), even seconds before the encoder counts as
  // stopped. Once dropped, it is dropped until the opener reports something other than it or that end:
  // taken in as the door leaves the end, it would show the wrong move and turn the encoder's direction
  // around. Asked before the protocol or anything else takes the report in, so what they know of the
  // closed end, a door closed by hand included, stands. Only for the opener's reports
  inline bool ESPHOME_ALWAYS_INLINE report_past_end_(DoorState reported);
  // A door state arrived: records it, and ends the wait for motion and the mark that the door is moved
  // by hand, unless it repeats an old state at rest that the encoder does not show. Returns whether
  // to drop it: that mark still stands. Where the encoder is the only source, it only ends the wait
  inline bool ESPHOME_ALWAYS_INLINE report_received_(DoorState door_state);
  // Whether motion from rest has lasted long enough to show; the first call starts the wait
  inline bool ESPHOME_ALWAYS_INLINE motion_lasted_();
  // For a door state taken at now
  inline MoveTimes ESPHOME_ALWAYS_INLINE move_times_(uint32_t now);
  // The count gives the door's position: none is estimated from the time a move takes
  constexpr bool position_measured_() const { return true; }
  // How long what waits behind a STOP waits for the door to stop, given the time the opener has to
  // answer it. STOP_WAIT_ENDS_WITH_MOVE while the door moves: the stopped watchdog
  // (check_encoder_stopped()) ends the wait
  inline uint32_t ESPHOME_ALWAYS_INLINE stop_wait_ms_(uint32_t answer_ms);
  // A door command went out, after any closing delay, busy line or press before it
  void press_sent_(DoorAction action);
  // The STOP at the end of a move to a position is about to be sent: where it stops is no end
  void position_stop_sent_() { this->host_()->encoder_.position_stop_sent(); }
  // A STOP that never goes out does not stop that move: the end the door reaches is a real one
  void stop_called_off_() { this->host_()->encoder_.position_stop_called_off(); }
  // The cover's saved position tells the protocol nothing: the saved calibration does
  // (encoder_calibration_loaded())
  constexpr void position_restored_(float) const {}
  // A door command came: a door that has arrived at its end is shown there now, not only after its
  // stopped wait, since a press that is to stop it would start it again
  inline void ESPHOME_ALWAYS_INLINE show_arrived_();
  // The door makes a move's first steps, or a press just went out to start one, and it does not read moving yet
  inline bool ESPHOME_ALWAYS_INLINE move_starting_();
  // A pulse meant to stop the door did not: the next Stop goes out again. Only on a board whose opener reports
  // nothing, where such a pulse can start the door
  inline bool ESPHOME_ALWAYS_INLINE stop_missed_();

  // The door stopped (check_encoder_stopped()). decreasing: the count went down; boundary_state: the end the
  // move was towards. While calibrating, it stopped by itself: that end is learned
  inline void ESPHOME_ALWAYS_INLINE learn_end_at_stop_(bool decreasing, DoorState boundary_state);
  // The same with both ends known: shows whether the door is at one, and corrects the end if it is off
  inline void ESPHOME_ALWAYS_INLINE check_ends_at_stop_(bool decreasing, DoorState boundary_state, bool stop_commanded);

  void encoder_save_();
  // The count goes the other way than assumed: turns the direction around, also of the move under way
  inline void ESPHOME_ALWAYS_INLINE turn_direction_around_();
};
#else
inline constexpr bool ENCODER_FITTED = false;

// Without one, only the opener's reports or the limit switches tell of the door. The calls below use no
// state but are not static: they share the names of the version above, and the name of a static method
// may not end in _
template<typename Host> class DoorEncoder : public DoorHost<Host> {
 protected:
  constexpr void encoder_loop_(uint32_t) const {}
  constexpr bool report_past_end_(DoorState) const { return false; }
  constexpr bool report_received_(DoorState) const { return false; }
  constexpr MoveTimes move_times_(uint32_t now) const { return {now, now}; }
  constexpr bool position_measured_() const { return false; }
  constexpr uint32_t stop_wait_ms_(uint32_t answer_ms) const { return answer_ms; }
  constexpr void press_sent_(DoorAction) const {}
  constexpr void position_stop_sent_() const {}
  constexpr void stop_called_off_() const {}
  void position_restored_(float position) { protocol_t<Host>::restored_at_boot(*this->host_(), position == 0.0f); }
  constexpr void show_arrived_() const {}
  constexpr bool move_starting_() const { return false; }
  constexpr bool ESPHOME_ALWAYS_INLINE stop_missed_() const { return false; }
};
#endif

}  // namespace esphome::ratgdo
