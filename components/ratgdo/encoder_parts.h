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

namespace esphome::ratgdo {

// The door encoder's members of the hub, a base of RATGDOComponent (and of the tests' FakeHost). Nothing on
// a board without an encoder
template<bool FITTED> class EncoderParts {};

// What DoorEncoder keeps in the hub: a member in DoorEncoder or DoorControl costs flash in every call, as their
// this pointer is then no longer the component's
template<> class EncoderParts<true> {
 public:
  void set_encoder_pin_a(InternalGPIOPin *pin) { this->encoder_input_.set_pin_a(pin); }
  void set_encoder_pin_b(InternalGPIOPin *pin) { this->encoder_input_.set_pin_b(pin); }

 protected:
  // First: every inlined call of an EncoderTracker function works out its address again, which takes one
  // instruction within the first 128 bytes of the component and two further on. The states fill its padding
  [[no_unique_address]] EncoderTracker encoder_{};
  DoorState protocol_door_state_{DoorState::UNKNOWN};
  DoorState encoder_door_state_{DoorState::UNKNOWN};
  DoorState dropped_past_end_{DoorState::UNKNOWN};  // the end report_past_end_() drops moves into; else UNKNOWN
  uint32_t encoder_motion_onset_ms_{0};
  esphome::sensor::Sensor *encoder_sensor_{nullptr};
  ESPPreferenceObject encoder_pref_;  // empty until setup_encoder_sensor(): a save before it goes nowhere
  EncoderInput encoder_input_;

 public:
  SingleObservable<ManuallyOperatedState, RATGDO_MANUALLY_OPERATED_OBSERVED> manually_operated_state{
      ManuallyOperatedState::NO};
};

}  // namespace esphome::ratgdo
