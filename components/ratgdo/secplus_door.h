#pragma once

#include "door_encoder.h"
#include "esphome/core/hal.h"
#include "hook_bases.h"
#include "ratgdo_state.h"
#include "secplus_encoder.h"
#include "secplus_press.h"

#include <cstdint>

namespace esphome::ratgdo {

// The hooks Security+ 1.0 and 2.0 answer alike and the last door press sent, inherited by Secplus1Door
// and Secplus2Door only: Security+'s answers, not defaults for another protocol (DoorProtocolContract
// has none).
struct SecplusSharedHooks : SecplusEncoderHooks<ENCODER_FITTED>, NoWrongWayCorrection, NoPressPlanning {
  // The opener reports the door's state, with an encoder too
  static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = false;
  // The opener reports a door that stopped mid-travel
  static constexpr bool REPORTS_STOPS = true;
  // A busy line, or on 1.0 the last press's release, can hold the STOP
  static constexpr bool STOP_WAIT_FROM_SEND = true;
  // The last press went out less than the protocol's PRESS_ANSWER_WAIT_MS ago and no report answered it
  template<typename Door> static bool press_unanswered(Door &door) {
    const DoorPressSent &press = door.protocol_.press_out_;
    return press.unanswered() && press.sent_within(millis(), decltype(door.protocol_)::PRESS_ANSWER_WAIT_MS);
  }
  // A brief beam break is not looked for: the opener reports the reversal it causes
  static constexpr bool beam_break(uint32_t, uint32_t, uint32_t, bool) { return false; }
  // A Toggle drops what was pending
  template<typename Door> static void toggle_pending(Door &door) { door.clear_pending_(); }
  // 1.0 presses only for a door that has to move (Secplus1Door::door_action()). 2.0 sends no TOGGLE to a door
  // that closes or has closed (Secplus2Door::door_press_due()); a CLOSE still goes out, and does not turn it
  template<typename Door> static constexpr bool drops_delayed_close(Door &) { return false; }
  // Opened from elsewhere while a Close is held back: the last press wins, and the Close would stop or turn the
  // door. Not soon after a press of ratgdo's own that may have opened it (any but a STOP): the Close came after
  // that. Not press_unanswered(): this report has just answered it. A first report, or the end of a move up,
  // is nobody's new press
  template<typename Door> static void door_state_changing(Door &door, DoorState state, uint32_t now) {
    SecplusEncoderHooks::door_state_changing(door, state, now);
    const DoorState from = *door.door_state;
    const DoorPressSent &press = door.protocol_.press_out_;
    if (opening_or_open(state) && from != DoorState::UNKNOWN && from != DoorState::OPENING &&
        (press.direction() == DoorState::STOPPED ||
         !press.sent_within(now, decltype(door.protocol_)::PRESS_ANSWER_WAIT_MS))) {
      door.drop_delayed_close_();
    }
  }
  // At rest, 1.0 makes no toggle of a STOP (Secplus1Door::door_action()) and the 2.0 opener ignores one
  template<typename Door> static constexpr bool stop_starts_door(Door &) { return false; }
  // The protocol queues its own presses when its line is busy
  static constexpr bool BLOCKS_DOOR_COMMANDS = false;
  template<typename Door> static constexpr bool door_command_blocked(Door &) { return false; }

 protected:
  DoorPressSent press_out_{};  // the last door press sent, until a report answers it
};

}  // namespace esphome::ratgdo
