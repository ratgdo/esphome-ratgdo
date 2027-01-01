#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/component.h"

#include <cstdint>

namespace esphome::ratgdo {

// While on, the opener's light flashes as the closing delay counts down
class CloseWarningLight final : public switch_::Switch, public RATGDOClient, public Component {
 public:
  void setup() override { this->restore(); }
  void write_state(bool state) override;
  // Its item in the hub's door_action_delayed function
  void on_door_action_delayed(DoorActionDelayed state);

 protected:
  void change_light_();
  void stop_flashing_();

  // The light is the other way round than before the flashing
  bool flashed_() const { return (this->changes_left_ & 1) != 0; }

  uint8_t changes_left_{0};  // of the light, one a second
  bool was_on_{false};       // the light, before the flashing
};

}  // namespace esphome::ratgdo
