#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "beam_breaks.h"
#include "door_encoder.h"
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
// at the break can still read clear). One read but not (yet) counted as the reversal makes the
// press wait this long once more: the opener's reversal is usually counted by then and calls it off
static constexpr uint32_t OBSTRUCTION_READ_MS = 150;
// How long a door counts as moving after a press that starts it: the limit switch or the encoder shows it later.
// If the opener missed the press, no repeat of it is sent until then. Without an encoder also the wait before the
// switches are read again for a door turned back to OPEN
static constexpr uint32_t LEAVING_MS = 2000;
// How long the wall button must read the same before it is reported: its contacts bounce
static constexpr uint32_t WALL_BUTTON_DEBOUNCE_MS = 50;
static_assert(WALL_BUTTON_DEBOUNCE_MS < (1u << 16), "the wall button's read time is kept in 16 bits");

// Where the door is known from: the base of DryContactDoor, with the DoorControl hooks that depend on it.
// Both classes also answer what DryContactDoor asks; the comments there say only how each one knows:
//   door_motion()               the door state, or the way the door has started to go before that shows it
//   is_closing()                the door closes, as far as an obstruction goes
//   came_down()                 the door, stopped mid-travel, went down last
//   may_still_close()           it reads OPENING only because the opener is assumed to have reversed it
//   end_shown()                 the end the door is at; any other state for none
// and take what it tells them:
//   limit_sensor_set()          the config names the limit switch at END (OPEN or CLOSED); the hub calls it
//   sync_door()                 a sync: the door's state is read again
//   press_going_out()           a press goes out (door_press_out())
//   wall_press()                the wall button was pressed
//   reversal_begins()           the opener reverses the door
//   rerun_called_off()          a new command came: one waiting to run again goes
//   waiting_press_called_off()  a press that waited was called off
using DryContactSource = std::conditional_t<ENCODER_FITTED, DryContactEncoder, DryContactSwitches>;

// The door action and wall button handling of DryContact, split out so unit tests can build it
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
  // Each loop: reads the wall button on the control line and reports it once debounced; a press
  // changes the door state as a press of its single button (wall_button_pressed()) and sends nothing
  void read_wall_button(uint32_t now);
  // See BeamBreaks::check()
  bool beam_break(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake);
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
  // The one button would open the closed door, or stop the one that closes. A close output does neither: its
  // press is dropped only at CLOSED, where it has nothing to do
  template<typename Door> static bool drops_delayed_close(Door &door) {
    // moving_(): neither a one-step wobble nor a press at OPEN whose switch has not released is a closing door
    const DoorState state = *door.door_state;
    return state == DoorState::CLOSED ||
           (door.moving_(state) && door_motion(door) == DoorState::CLOSING && !door.protocol_.closes_without_sensors());
  }
  static constexpr bool STOP_WAIT_FROM_SEND = false;
  // No opener reports: how long the count moves before a door at rest counts as moving
  static constexpr uint32_t REPORT_WAIT_MS = 500;
  // The STOP pulse has settled by then
  static constexpr uint32_t STOP_ANSWER_WAIT_MS = 2000;
  // The closed limit or the encoder shows CLOSED: nothing to correct
  template<typename Door> static DoorState door_state_received(Door &, DoorState reported, bool) { return reported; }
  template<typename Door> static void restored_at_boot(Door &, bool) {}
  template<typename Door> static void encoder_step(Door &, int16_t) {}
  // Nothing to read back after an end only the encoder shows
  template<typename Door> static void encoder_end_inferred(Door &, DoorState) {}
  // A STOP of ratgdo's own goes only to a door that reads CLOSING while the beam is blocked: one that
  // opens is left to open, also when the opener is only assumed to have reversed it
  template<typename Door> static bool own_stop_ruled_out(Door &door) {
    return press_ruled_out(door, DoorAction::STOP, /* own_stop= */ true);
  }
  // A gap that ended before the close is not what the opener reverses the door for
  template<typename Door> static void door_state_changing(Door &door, DoorState state, uint32_t now) {
    DryContactSource::door_state_changing(door, state, now);
    if (state == DoorState::CLOSING) {
      door.obstruction_input_.forget_gap();
    }
  }
  // The pin is the only source: shown as it is, and none ages out. A sensor that trips while the door
  // closes makes the opener reverse it
  template<typename Door> static void obstruction_checked(Door &, uint32_t) {}
  template<typename Door> static ObstructionState pin_obstruction_state(Door &door, bool obstructed);
  // A press went out, at once or once the one before it released: what it does to the door is
  // recorded and its timers start now, so one called off unsent leaves nothing to undo
  template<typename Door> static void door_press_out(Door &door, DoorAction action);

 protected:
  // Whether the blocked beam rules out the press about to go out (beam_rules_out()). Never an Open with an
  // output of its own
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
      wait_for_obstruction_read<TIMER, Run>(door, command, /* again= */ true);
    } else {
      run(door, command);
    }
  }
  // With again, waits once more if the beam is blocked but not long enough to count: the next checks
  // usually read it clear or count it. Only once, so a flickering beam cannot hold a Stop back
  template<uint32_t TIMER, typename Run, typename Door>
  static void wait_for_obstruction_read(Door &door, DoorAction command, bool again) {
    door.set_timeout(TIMER, OBSTRUCTION_READ_MS, [&door, command, again] {
      if (again && door.protocol_.beam_.undecided()) {
        wait_for_obstruction_read<TIMER, Run>(door, command, /* again= */ false);
      } else {
        Run{}(door, command);
      }
    });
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

  // The small members after it fill its padding
  [[no_unique_address]] BeamBreaks beam_{};
  // Bit fields: as two bytes they would cost 4 bytes of RAM
  // The action whose press holds the outputs or has just released them (TIMEOUT_DRY_CONTACT_PRESS
  // pending); UNKNOWN once the line is free
  DoorAction pressed_ : 4 {DoorAction::UNKNOWN};
  // The action waiting for that press to end, UNKNOWN for none
  DoorAction waiting_ : 4 {DoorAction::UNKNOWN};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
