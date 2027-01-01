#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"

namespace esphome::ratgdo {

// The LED
class RATGDOSwitch final : public switch_::Switch, public RATGDOClient, public Component {
 public:
  void dump_config() override;
  void setup() override;

  void write_state(bool state) override;
  void set_pin(GPIOPin *pin) { this->pin_ = pin; }

 protected:
  GPIOPin *pin_;
};

}  // namespace esphome::ratgdo
