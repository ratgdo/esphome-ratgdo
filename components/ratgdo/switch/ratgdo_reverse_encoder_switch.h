#pragma once

#include "../ratgdo.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

// Compiled only with an encoder: switch/__init__.py refuses it on other boards
class RATGDOReverseEncoderSwitch : public switch_::Switch, public RATGDOClient {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  RATGDOReverseEncoderSwitch() {}
  // From the hub's setup(): loads the saved setting
  void setup();

 protected:
  void write_state(bool state) override;

  ESPPreferenceObject pref_;
};

}  // namespace esphome::ratgdo
