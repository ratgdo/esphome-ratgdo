#pragma once

#include "esphome/components/switch/switch.h"
#include "esphome/core/gpio.h"

namespace esphome::ratgdo {

// The LED
class RATGDOSwitch final : public switch_::Switch {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  RATGDOSwitch() {}
  // From the hub's setup()
  void setup();

  void write_state(bool state) override;
  void set_pin(GPIOPin *pin) { this->pin_ = pin; }

 protected:
  GPIOPin *pin_;
};

}  // namespace esphome::ratgdo
