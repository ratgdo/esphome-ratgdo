#pragma once

namespace esphome::ratgdo::secplus2 {

// What Secplus2Door asks the door encoder about the closed end. Without one the opener's reports alone count
template<bool FITTED> struct Secplus2Encoder {
  // Which end of the count is the closed one is known, or there is no count to ask
  template<typename Door> static constexpr bool closed_end_known(Door &) { return true; }
  // The count shows the door off the closed end
  template<typename Door> static constexpr bool off_the_bottom(Door &) { return false; }
};

template<> struct Secplus2Encoder<true> {
  template<typename Door> static bool closed_end_known(Door &door) { return door.encoder_.direction_known(); }
  // The calibrated count is more than a step from the closed end (recalculate_encoder_state()'s tolerance);
  // false while the direction is not known, which end is closed being a guess. Out of line: received() and
  // on_encoder_update() both use it
  template<typename Door> static bool __attribute__((noinline)) off_the_bottom(Door &door) {
    return door.encoder_.calibrated() && door.encoder_.direction_known() && door.encoder_.steps_to_closed() > 1;
  }
};

}  // namespace esphome::ratgdo::secplus2
