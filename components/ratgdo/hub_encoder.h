#pragma once

#include "door_encoder.h"
#include "encoder_input.h"
#include "encoder_tracker.h"
#include "esphome/core/defines.h"
#include "esphome/core/gpio.h"
#include "esphome/core/preferences.h"
#include "observable.h"
#include "ratgdo_state.h"

#include <cstdint>

#ifndef RATGDO_MANUALLY_OPERATED_OBSERVED
#error "RATGDO_MANUALLY_OPERATED_OBSERVED must be defined by codegen"
#endif

namespace esphome::ratgdo {

// The hub's members for the door encoder, a base of RATGDOComponent (and of the tests' FakeHost). Nothing on
// a board without one
template<bool FITTED> class HubEncoder {};

// What DoorEncoder keeps in the hub: a member in DoorEncoder or DoorControl costs flash in every call, as their
// this pointer is then no longer the component's
template<> class HubEncoder<true> {
 public:
  void set_encoder_pin_a(InternalGPIOPin *pin) { this->encoder_input_.set_pin_a(pin); }
  void set_encoder_pin_b(InternalGPIOPin *pin) { this->encoder_input_.set_pin_b(pin); }
  // Dry contact: the Encoder Reverse switch, at boot and when it is switched. After the latter
  // recalculate_encoder_state() follows
  void set_reverse_encoder(bool reverse) { this->encoder_.set_reversed(reverse); }

 protected:
  // First: every inlined call of an EncoderTracker function works out its address again, which takes one
  // instruction within the first 128 bytes of the component and two further on. The small members fill its padding
  [[no_unique_address]] EncoderTracker encoder_{};
  DoorState protocol_door_state_{DoorState::UNKNOWN};
  DoorState encoder_door_state_{DoorState::UNKNOWN};
  DoorState dropped_past_end_{DoorState::UNKNOWN};  // the end report_past_end_() drops moves into; else UNKNOWN

 public:
  SingleObservable<ManuallyOperatedState, RATGDO_MANUALLY_OPERATED_OBSERVED> manually_operated_state{
      ManuallyOperatedState::NO};

 protected:
  uint32_t encoder_motion_onset_ms_{0};
  esphome::sensor::Sensor *encoder_sensor_{nullptr};
  ESPPreferenceObject encoder_pref_;  // empty until setup_encoder_sensor(): a save before it goes nowhere
  EncoderInput encoder_input_;
};

}  // namespace esphome::ratgdo
