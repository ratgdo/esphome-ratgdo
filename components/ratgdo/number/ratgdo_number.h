#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/number/number.h"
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

class RATGDONumber final : public number::Number, public RATGDOClient {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  RATGDONumber() {}
  // From the hub's setup(): loads the saved value
  void setup();
  void set_number_type(NumberType number_type) { this->number_type_ = number_type; }
  void update_state(float value);
  void control(float value) override;

 protected:
  NumberType number_type_;
  ESPPreferenceObject pref_;
};

}  // namespace esphome::ratgdo
