#pragma once

#include "door_control.h"
#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The hooks Security+ 1.0 and 2.0 answer alike, inherited by Secplus1Door and Secplus2Door only:
// Security+'s answers, not defaults for another protocol (DoorProtocolContract has none).
struct SecplusSharedHooks {
    // The opener reports the door's state, with an encoder too
    static constexpr bool ENCODER_IS_ONLY_DOOR_SOURCE = false;
    // An OPENING or CLOSING the opener reports teaches the encoder's direction, which goes to the
    // protocol's encoder_direction_learned() (secplus_door_impl.h)
    template <typename Door>
    static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door& door, DoorState state, uint32_t now);
    // The encoder latched a direction: a new move's, until the opener reports what it was
    template <typename Door>
    static void encoder_direction_latched(Door& door)
    {
        if constexpr (ENCODER_FITTED) {
            door.flags_.enc_dir_new = true;
        }
    }
    // Each state the opener reports, shown or not (door_state_received()): whether the direction
    // latched can still be a new move's
    template <typename Door>
    static void encoder_direction_reported(Door& door, DoorState state);
    // The opener reports a door that stopped mid-travel
    static constexpr bool REPORTS_STOPS = true;
    // No OPEN or CLOSE input of its own: a press is a toggle byte or a packet
    static constexpr bool has_output_for(DoorAction) { return false; }
    // A brief beam break is not looked for: the opener reports the reversal it causes
    static constexpr bool beam_break(uint32_t, uint32_t, bool) { return false; }
    // The wrong-direction correction is dry contact's
    template <typename Door>
    static void direction_intended(Door&, int8_t) { }
    template <typename Door>
    static void correction_dir_set(Door&, DoorPending) { }
    template <typename Door>
    static constexpr bool correction_goes_way(Door&, DoorPending, DoorAction) { return false; }
    template <typename Door>
    static void correction_called_off(Door&) { }
    template <typename Door>
    static void correct_direction(Door&, DoorState) { }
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
    // Nothing of dry contact's: there is no press direction to keep for the encoder
    template <typename Door>
    static void press_called_off_moving(Door&) { }
    template <typename Door>
    static constexpr bool close_after_stop(Door&) { return false; }
};

} // namespace esphome::ratgdo
