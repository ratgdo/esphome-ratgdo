#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/number/number.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

enum NumberType {
#ifndef PROTOCOL_DRYCONTACT  // number/__init__.py refuses both there
  RATGDO_CLIENT_ID,
  RATGDO_ROLLING_CODE_COUNTER,
#endif
  RATGDO_OPENING_DURATION,
  RATGDO_CLOSING_DURATION,
#ifdef RATGDO_USE_CLOSING_DELAY
  RATGDO_CLOSING_DELAY,
#endif
#ifdef RATGDO_USE_DISTANCE_SENSOR
  RATGDO_TARGET_DISTANCE_MEASUREMENT,
#endif
};

// Stays a component until ESPHome 2027.1.0 (#739): setup() makes the preference, and on ESP8266 a saved value's slot
// follows the order preferences are made in.
class RATGDONumber final : public number::Number, public RATGDOClient, public Component {
 public:
  void setup() override;
  void set_number_type(NumberType number_type) { this->number_type_ = number_type; }
  // other esphome components that persist state in the flash have HARDWARE priority
  // ensure we get initialized before them, so that the state doesn't get invalidated
  // by components that might be added in the future
  float get_setup_priority() const override { return setup_priority::HARDWARE + 1; }

  void update_state(float value);
  void control(float value) override;

 protected:
  NumberType number_type_;
  ESPPreferenceObject pref_;
};

}  // namespace esphome::ratgdo
