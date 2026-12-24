#pragma once

#include "../ratgdo.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

// Dry contact's Encoder Reverse: which way the count goes as the door opens
class RATGDOReverseEncoderSwitch : public switch_::Switch, public RATGDOClient, public Component {
 public:
  void dump_config() override;
  void setup() override;

  void write_state(bool state) override;

 protected:
  ESPPreferenceObject pref_;
};

}  // namespace esphome::ratgdo
