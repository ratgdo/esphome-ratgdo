#pragma once

#include "esphome/core/helpers.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// What a door encoder adds to the hooks Security+ 1.0 and 2.0 share, the base of SecplusSharedHooks
// (secplus_door.h): the encoder's direction, learned from the opener's reports. Nothing without one
template<bool FITTED> struct SecplusEncoderHooks {
  template<typename Door> static void door_state_changing(Door &, DoorState, uint32_t) {}
  template<typename Door> static void encoder_direction_reported(Door &, DoorState) {}
};

// The definitions are in secplus_encoder_impl.h
template<> struct SecplusEncoderHooks<true> {
  // An OPENING or CLOSING the opener reports teaches the encoder's direction, which goes to the
  // protocol's encoder_direction_learned()
  template<typename Door>
  static inline void ESPHOME_ALWAYS_INLINE door_state_changing(Door &door, DoorState state, uint32_t now);
  // Each state the opener reports, shown or not (door_state_received()): whether the direction
  // latched can still be a new move's
  template<typename Door> static void encoder_direction_reported(Door &door, DoorState state);
};

}  // namespace esphome::ratgdo
