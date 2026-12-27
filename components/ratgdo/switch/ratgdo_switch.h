#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/preferences.h"

namespace esphome::ratgdo {

enum SwitchType {
  RATGDO_LED,
  RATGDO_REVERSE_ENCODER,
};

class RATGDOSwitch : public switch_::Switch, public RATGDOClient, public Component {
 public:
  void dump_config() override;
  void setup() override;
  void set_switch_type(SwitchType switch_type) { this->switch_type_ = switch_type; }

  void write_state(bool state) override;
  void set_pin(GPIOPin *pin) { this->pin_ = pin; }

 protected:
  SwitchType switch_type_;
  GPIOPin *pin_;
#ifdef RATGDO_USE_ENCODER
  ESPPreferenceObject pref_;  // of the Encoder Reverse switch
#endif
};

}  // namespace esphome::ratgdo
