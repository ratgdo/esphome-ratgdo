#pragma once

#include "door_control.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The encoder and Toggle hooks Security+ 1.0 and 2.0 answer alike, inherited by Secplus1Door and
// Secplus2Door only: Security+'s answers, not defaults for another protocol (DoorProtocolContract
// has none). The opener reports its own ends, the encoder's count only once manual operation
// latched, and only a calibrated count reports motion
struct SecplusSharedHooks {
    template <typename Door>
    static bool encoder_owns_ends(Door& door) { return *door.manually_operated_state == ManuallyOperatedState::YES; }
    template <typename Door>
    static constexpr bool encoder_reports_motion(Door&, bool calibrated) { return calibrated; }
    // No encoder state is taken before the opener's; a move's times are when its states arrive
    template <typename Door>
    static void encoder_state_first(Door&, DoorState) { }
    template <typename Door>
    static constexpr uint32_t move_arrived_ms(Door&, uint32_t now) { return now; }
    template <typename Door>
    static constexpr uint32_t move_started_ms(Door&, uint32_t now) { return now; }
    template <typename Door>
    static constexpr bool move_first_steps(Door&) { return false; }
    // The opener's reports teach the encoder's direction (set_resolved_door_state())
    static constexpr bool LEARNS_ENCODER_DIRECTION = true;
    // The wrong-direction correction is dry contact's
    template <typename Door>
    static void correction_dir_set(Door&, DoorPending) { }
    template <typename Door>
    static constexpr bool correction_goes_way(Door&, DoorPending, DoorAction) { return false; }
    template <typename Door>
    static void correction_called_off(Door&) { }
    template <typename Door>
    static void correct_direction(Door&, DoorState, int8_t, bool) { }
    // A Toggle drops what was pending
    template <typename Door>
    static constexpr bool toggle_pending(Door&) { return false; }
};

} // namespace esphome::ratgdo
