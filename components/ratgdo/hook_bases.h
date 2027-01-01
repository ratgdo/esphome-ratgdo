#pragma once

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// Groups of DoorControl hooks (DoorProtocolContract) for a feature that more than one protocol class does
// without. Not defaults: a class says so by naming the base. One that answers a hook of a base itself does not name
// that base, and writes out the others too

// No correction of a door that goes the wrong way, as DryContactEncoder makes it
struct NoWrongWayCorrection {
  static constexpr bool CORRECTS_DIRECTION = false;
  template<typename Door> static void direction_intended(Door &, int8_t) {}
  template<typename Door> static void correction_dir_set(Door &, DoorPending) {}
  template<typename Door> static constexpr bool correction_goes_way(Door &, DoorPending, DoorAction) { return false; }
  template<typename Door> static void correction_called_off(Door &) {}
  template<typename Door> static void correct_direction(Door &) {}
};

// No Close that the opener warns of first, as Security+ 2.0 has
struct NoCloseWarning {
  template<typename Door> static void plain_close_asked(Door &) {}
  template<typename Door> static constexpr bool close_warns(Door &) { return false; }
};

// No planning of presses from the last state, as DryContactSwitches does it: DoorControl goes on with the command
struct NoPressPlanning {
  template<typename Door> static constexpr bool multi_press(Door &, DoorAction, DoorAction) { return false; }
  template<typename Door> static constexpr bool move_press_reverses(Door &, float, float) { return false; }
  template<typename Door> static constexpr bool stop_press_reversed(Door &, DoorState, DoorPending) { return false; }
};

}  // namespace esphome::ratgdo
