#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/cover/cover.h"

namespace esphome::ratgdo {

class RATGDOCover final : public cover::Cover, public RATGDOClient {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  RATGDOCover() {}
  // From the hub's setup(): restores the saved position
  void setup();

  cover::CoverTraits get_traits() override;
  void on_door_state(DoorState state);

 protected:
  void control(const cover::CoverCall &call) override;
};

}  // namespace esphome::ratgdo
