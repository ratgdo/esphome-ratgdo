#include "ratgdo_switch.h"

namespace esphome::ratgdo {

void RATGDOSwitch::setup() {
  this->pin_->setup();
  this->restore(false);  // the pin of an ESP32 can still be on from before a restart
}

void RATGDOSwitch::write_state(bool state) {
  this->pin_->digital_write(state);
  this->publish_state(state);
}

}  // namespace esphome::ratgdo
