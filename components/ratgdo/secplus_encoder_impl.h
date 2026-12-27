#pragma once

// Definitions of SecplusEncoderHooks (secplus_encoder.h), for a board with an encoder. Compiled once, with
// DoorControl's definitions, by door_control.cpp. Door is the RATGDOComponent the door belongs to (the tests'
// FakeHost), reached as SecplusEncoderHooks is its friend.

#ifdef RATGDO_IMPL

#include "secplus_encoder.h"

#include <cstdlib>

namespace esphome::ratgdo {

template<typename Door> void SecplusEncoderHooks<true>::door_state_changing(Door &door, DoorState state, uint32_t now) {
  // Only a direction from this move counts (encoder_direction_reported()). The opener can report
  // a move before its first step, and the direction latched is then the last move's: the one
  // it reversed, or the one that brought the door to rest, as the stopped watchdog can wait
  // longer than the pause before the next move
  if (state_moving(state) && door.encoder_.direction_new(now)) {
    learn_direction(door, door.encoder_.direction(), state == DoorState::OPENING);
  }
}

template<typename Door> void SecplusEncoderHooks<true>::learn_direction(Door &door, int steps, bool opened) {
  const bool wrong_way = door.encoder_.opens(steps) != opened;
  if (wrong_way) {
    door.encoder_.set_reversed(!door.encoder_.reversed());
    ESP_LOGI(TAG, "Auto-calibrated encoder direction: reverse_encoder=%d", door.encoder_.reversed());
  }
  if (wrong_way || !door.encoder_.direction_known()) {
    door.encoder_.set_direction_known();
    door.encoder_save_();
  }
}

template<typename Door> void SecplusEncoderHooks<true>::encoder_direction_reported(Door &door, DoorState state) {
  // protocol_door_state_ still has the last state received: usually the opener's report, but one
  // ratgdo worked out itself (after Encoder Reverse is switched, or Security+ 2.0's STOPPED) can be in
  // it too
  const DoorState last = door.protocol_door_state_;
  if (state == last) {
    return;
  }
  if (state_moving(state)) {
    door.encoder_.move_reported();
    if (!state_moving(last)) {
      return;  // from rest: a direction latched since the report before is this move's
    }
  } else if (state_at_end(state) && last == way_for(state == DoorState::OPEN)) {
    // An opener that reports every move before its first step teaches the direction only here: by the way the
    // count went since that report, whatever the door did in between and while it settled
    const int steps = door.encoder_.steps_since_report();
    if (std::abs(steps) > EncoderTracker::REVERSAL_STEPS) {
      learn_direction(door, steps, state == DoorState::OPEN);
    }
  }
  // One latched before a report at rest is the ended move's, and in a reversal it can be either move's, as
  // its first steps do not flip the latch yet
  door.encoder_.direction_reported();
}

}  // namespace esphome::ratgdo

#endif  // RATGDO_IMPL
