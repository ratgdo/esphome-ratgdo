#pragma once

#include "door_control.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The hooks Security+ 1.0 and 2.0 answer alike, inherited by Secplus1Door and Secplus2Door only:
// Security+'s answers, not defaults for another protocol (DoorProtocolContract has none). The opener
// reports its own ends, the encoder's count only once manual operation latched, and only a
// calibrated count reports motion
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
    // An OPENING or CLOSING the opener reports teaches the encoder's direction, which goes to the
    // protocol's encoder_direction_learned() (secplus_door_impl.h)
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door& door, DoorState state, uint32_t now);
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
    // No dry contact multi-press planning: DoorControl sends the command, and nothing is run again
    template <typename Door>
    static constexpr bool multi_press(Door&, DoorAction, DoorAction) { return false; }
    template <typename Door>
    static void cancel_rerun(Door&) { }
    template <typename Door>
    static constexpr bool move_press_reverses(Door&, float, float) { return false; }
    template <typename Door>
    static constexpr bool stop_press_reversed(Door&, DoorState, DoorPending) { return false; }
    // Nothing of dry contact's: the opener reports its stops, and there is no press direction to
    // keep for the encoder
    template <typename Door>
    static constexpr bool stop_wait_on_encoder(Door&, uint32_t&) { return false; }
    template <typename Door>
    static void press_called_off_moving(Door&) { }
    template <typename Door>
    static constexpr bool close_after_stop(Door&) { return false; }
    template <typename Door>
    static void encoder_move_started(Door&) { }
    template <typename Door>
    static void encoder_stopped(Door&) { }
};

} // namespace esphome::ratgdo
