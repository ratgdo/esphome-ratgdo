#include "ratgdo_switch.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.switch");

void RATGDOSwitch::dump_config() {
  LOG_SWITCH("", "RATGDO Switch", this);
  ESP_LOGCONFIG(TAG, "  Type: LED");
}

void RATGDOSwitch::setup() { this->pin_->setup(); }

void RATGDOSwitch::write_state(bool state) {
  this->pin_->digital_write(state);
  this->publish_state(state);
}

}  // namespace esphome::ratgdo
