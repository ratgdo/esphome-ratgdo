#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "door_protocol.h"
#include "dry_contact_encoder.h"
#include "dry_contact_switches.h"
#include "ratgdo_state.h"

#include <type_traits>

namespace esphome::ratgdo::dry_contact {

// How long door_action() holds an output: a press of the single button, or of the open or close input
static constexpr uint32_t PRESS_MS = 500;
// How long the outputs stay released after a press before the next one: an opener counts a rise as
// a new press only after the line has been low a while (a Genie CM7600IC missed one after 50 ms,
// and counted it after 100 ms)
static constexpr uint32_t PRESS_RELEASE_MS = 100;
// A press due while the door closes, with an obstruction sensor fitted, waits this much longer: a
// beam break just before it is read by obstruction_loop() up to two checks later (a check comes
// once more than OBSTRUCTION_CHECK_PERIOD has passed, up to a loop late, and the check under way
// at the break can still read clear). One read but not yet as long as REVERSAL_BREAK_MS makes the
// press wait this long once more: the opener's reversal is counted by then and calls it off
static constexpr uint32_t OBSTRUCTION_READ_MS = 150;
// How long the wall button must read the same before it is reported: its contacts bounce
static constexpr uint32_t WALL_BUTTON_DEBOUNCE_MS = 50;
static_assert(WALL_BUTTON_DEBOUNCE_MS < (1u << 16), "the wall button's read time is kept in 16 bits");

// Where the door is known from: the base of DryContactDoor, with the DoorControl hooks that depend on it.
// Both classes also answer what DryContactDoor asks; the comments there say only how each one knows:
//   door_motion()               the door state, or the way the door has started to go before that shows it
//   is_closing()                the door closes, as far as an obstruction goes
//   came_down()                 the door, stopped mid-travel, went down last
//   may_still_close()           it reads OPENING only because the opener is assumed to have reversed it
//   at_end()                    the door is at the end an Open or a Close asks for
// and take what it tells them:
//   limit_reported()            a limit switch changed and its state was reported
//   press_going_out()           a press goes out (door_press_out())
//   wall_press()                the wall button was pressed
//   reversal_begins()           the opener reverses the door
//   rerun_called_off()          a new command came: one waiting to run again goes
//   waiting_press_called_off()  a press that waited was called off
using DryContactSource = std::conditional_t<ENCODER_FITTED, DryContactEncoder, DryContactSwitches>;

// The limit switch and door action handling of DryContact, split out so unit tests can build it
// against a fake host instead of ESPHome, as DoorControl is for RATGDOComponent. Host is the class
// that derives from this one (CRTP): DryContact on the device. The definitions are in
// dry_contact_door_impl.h, compiled once in dry_contact.cpp, and those DoorControl needs in
// dry_contact_presses_impl.h, compiled by door_control.cpp. The pins live in Host.
template<typename Host> class DryContactDoor : public DryContactSource {
  friend DryContactSource;

 public:
  // Presses the outputs for action; while a press is held or just released, the action waits
  // and goes out as a press of its own once the line has been low PRESS_RELEASE_MS. The last
  // action to wait is the one sent
  void door_action(DoorAction action);
  // The action waiting for the press before it. An Open or Close waiting to run again
  // (multi_press()) goes too, and is not returned: its first press went out
  DoorAction cancel_queued_door_commands();
  void set_open_limit(bool state) { this->set_limit_(true, state); }
  void set_close_limit(bool state) { this->set_limit_(false, state); }
  void send_door_state();
  // Each loop: reads the wall button on the control line and reports it once debounced; a press
  // changes the door state as a press of its single button (wall_button_pressed()) and sends nothing
  void read_wall_button(uint32_t now);
  // Against the learned pulse rate, see dry_contact_door_impl.h
  bool beam_break(uint32_t pulses, uint32_t elapsed_ms, bool awake);
  // With discrete_controls; a stopped opener answers the single button by reversing its last move.
  // The board's discrete outputs are configured either way, so a pin alone does not say
  bool has_output_for(DoorAction action) {
    return this->host_()->discrete_controls_ &&
           ((action == DoorAction::OPEN && this->host_()->discrete_open_pin_ != nullptr) ||
            (action == DoorAction::CLOSE && this->host_()->discrete_close_pin_ != nullptr));
  }

  // DoorControl hooks. DoorProtocolContract (door_protocol.h) says what each one asks; the comments
  // here say why this protocol's answer differs
  // Nothing is left under way to drop
  void door_press_skipped() {}
  // The opener cannot count another press while the wall button holds its control line: the
  // person at the wall wins, and a door command is ignored
  static constexpr bool BLOCKS_DOOR_COMMANDS = true;
  template<typename Door> static bool door_command_blocked(Door &door) {
    return *door.button_state == ButtonState::PRESSED;
  }
  // With a close output
  bool closes_without_sensors() { return this->has_output_for(DoorAction::CLOSE); }
  static constexpr bool CLOSE_FALLBACK_AS_SENT = false;
  // In door_press_out(): a press can wait for the one before it
  static constexpr bool REPORTS_PRESS_SENT = true;
  static constexpr bool STOP_WAIT_FROM_SEND = false;
  // The STOP pulse has settled by then
  static constexpr uint32_t STOP_ANSWER_WAIT_MS = 2000;
  // No press is matched to the report that answers it
  template<typename Door> static constexpr bool press_unanswered(Door &) { return false; }
  // The closed limit or the encoder shows CLOSED: nothing to correct
  template<typename Door> static DoorState door_state_received(Door &, DoorState reported, bool) { return reported; }
  template<typename Door> static void restored_at_boot(Door &, bool) {}
  template<typename Door> static void encoder_step(Door &, int16_t) {}
  // Nothing to read back after an end only the encoder shows
  template<typename Door> static void encoder_end_inferred(Door &, DoorState) {}
  // The one button has no other press to try
  template<typename Door> static constexpr bool turn_after_unanswered_stop(Door &, DoorPending) { return false; }
  // A STOP of ratgdo's own goes only to a door that reads CLOSING while the beam is blocked: one that
  // opens is left to open, also when the opener is only assumed to have reversed it
  template<typename Door> static bool own_stop_ruled_out(Door &door) {
    return press_ruled_out(door, DoorAction::STOP, true);
  }
  // The pin is the only source: shown as it is, and none ages out. A sensor that trips while the door
  // closes makes the opener reverse it
  template<typename Door> static void obstruction_checked(Door &, uint32_t) {}
  template<typename Door> static ObstructionState pin_obstruction_state(Door &door, bool obstructed);
  // A press went out, at once or once the one before it released: what it does to the door is
  // recorded and its timers start now, so one called off unsent leaves nothing to undo
  template<typename Door> static void door_press_out(Door &door, DoorAction action);

 protected:
  // Whether the blocked beam rules out the press about to go out: any that could close the door, and
  // a STOP the user did not ask for (own_stop, or a command waits behind it) unless the door closes
  template<typename Door> static bool press_ruled_out(Door &door, DoorAction action, bool own_stop = false);
  // The opener reversed the closing door for an obstruction
  template<typename Door> static void opener_reversed(Door &door);
  // A wall button press: calls off what ratgdo had planned (call_off_planned_()), and changes the
  // door as a press of its single button
  template<typename Door> static void wall_button_pressed(Door &door);
  // Runs what is due now; while the door closes with an obstruction sensor fitted, on TIMER after
  // OBSTRUCTION_READ_MS, once obstruction_loop() has read a beam break from just before now, so the
  // opener's reversal can call it off (opener_reversed()). run captures nothing, so the callback
  // stays within the scheduler's inline storage
  template<uint32_t TIMER, typename Door, typename Run>
  static void after_obstruction_read(Door &door, DoorAction command, Run run) {
    if (door.flags_.obstruction_sensor_detected && is_closing(door)) {
      wait_for_obstruction_read<TIMER, Run>(door, command, true);
    } else {
      run(door, command);
    }
  }
  // With again, waits once more if the beam is blocked but not long enough to count: the next check
  // or two reads it clear or counts it. Only once, so a flickering beam cannot hold a Stop back
  template<uint32_t TIMER, typename Run, typename Door>
  static void wait_for_obstruction_read(Door &door, DoorAction command, bool again) {
    door.set_timeout(TIMER, OBSTRUCTION_READ_MS, [&door, command, again] {
      const uint8_t blocked_ms = door.protocol_.blocked_ms_;
      if (again && blocked_ms != 0 && blocked_ms < REVERSAL_BREAK_MS) {
        wait_for_obstruction_read<TIMER, Run>(door, command, false);
      } else {
        Run{}(door, command);
      }
    });
  }
  static constexpr float BEAM_BREAK_MARGIN = 3;        // pulses per check below the learned rate
  static constexpr uint8_t PULSE_AVERAGE_CHECKS = 40;  // checks per block average, about 2 s
  // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
  static constexpr uint8_t SLOWER_SENSOR_CHECKS = 20;
  // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
  // below it two checks in three, while one walking through the beam is gone within 20 checks
  static constexpr uint8_t SLOWER_SENSOR_WINDOW = 30;
  // The longest a reported beam break holds, see beam_break()
  static constexpr uint16_t HOLD_MS = 30000;
  // How long the beam must be missing while the door closes to count as the opener reversing it: a
  // shorter loss (a glitch) only shows as an obstruction. Someone walking through breaks it longer
  static constexpr uint8_t REVERSAL_BREAK_MS = 75;
  static constexpr uint8_t BREAK_COUNTED = 255;  // blocked_ms_: that long was reached

  void clear_low_run_() {
    this->low_history_ = 0;
    this->low_sum_ = 0;
    this->low_checks_ = 0;
  }

  // Starts a new block average from avg
  void set_pulse_average_(float avg) {
    this->pulse_average_ = avg;
    this->pulse_sum_ = 0;
    this->pulse_checks_ = 0;
  }
  // Records one limit input (also on a sync reread) and whether the door was at that limit just
  // before, then reports the state
  void set_limit_(bool open, bool state);
  // A limit turned on (reached): the door is at rest there, and a Stop still waiting for the
  // press before it would start it again. A command behind it stays: it runs from the limit
  void drop_waiting_stop_(bool reached) {
    if (reached && this->waiting_ == DoorAction::STOP) {
      this->waiting_ = DoorAction::UNKNOWN;
      this->parent_()->stop_called_off_();
    }
  }
  // Drives action's outputs high, then releases them after PRESS_MS
  void press_(DoorAction action);
  // The line has been low PRESS_RELEASE_MS (and, closing with a press waiting, the obstruction
  // checks have covered it): the press waiting, if any, goes out
  void line_free_();
  // Drives action's outputs to level: the single button, and the open or close input if fitted
  void write_outputs_(DoorAction action, bool level);

  Host *host_() { return static_cast<Host *>(this); }
  // The RATGDOComponent the protocol reports to (RATGDOComponent itself in the tests' harness)
  auto *parent_() { return this->host_()->ratgdo_; }

  // The small members first: they fill the padding behind those of DryContactSwitches
  uint8_t pulse_checks_{0};  // of the block average, see beam_break()
  // How much longer a beam break reported while closing holds (opener_reversed()); 0: none does
  uint16_t hold_left_ms_{0};
  // Learned obstruction pulse rate, see beam_break()
  float pulse_average_{0};  // pulses per check period, 0 until learned
  float pulse_sum_{0};
  float low_sum_{0};         // of the beam break checks since the latest run of them began
  uint32_t low_history_{0};  // one bit per recent closing check, set for a beam break
  uint16_t low_checks_{0};
  // How long the beam has been missing since the last clear check, going by the pulses missed
  uint8_t blocked_ms_{0};
  // Bit fields, so blocked_ms_ above costs no RAM
  // The action whose press holds the outputs or has just released them (TIMEOUT_DRY_CONTACT_PRESS
  // pending); UNKNOWN once the line is free
  DoorAction pressed_ : 4 {DoorAction::UNKNOWN};
  // The action waiting for that press to end, UNKNOWN for none
  DoorAction waiting_ : 4 {DoorAction::UNKNOWN};
  // The door state the limits last showed, reported to the parent
  DoorState door_state_{DoorState::UNKNOWN};
  // One limit switch input: reached, and whether the door was at that limit just before its
  // latest update
  struct Limit {
    uint8_t reached : 1;
    uint8_t last : 1;
  };
  struct {
    Limit open;
    Limit close;
  } limits_{};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
