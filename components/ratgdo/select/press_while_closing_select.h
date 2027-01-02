#pragma once

#include "../ratgdo.h"
#include "esphome/components/select/select.h"
#include "esphome/core/defines.h"
#include "esphome/core/preferences.h"

#ifdef RATGDO_USE_PRESS_WHILE_CLOSING
namespace esphome::ratgdo {

// What the opener does on a press while the door closes, kept over a restart
class PressWhileClosingSelect final : public select::Select, public RATGDOClient {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  PressWhileClosingSelect() {}
  // From the hub's setup(): loads the saved value once every component is set up
  void setup();

 protected:
  void control(size_t index) override;

  ESPPreferenceObject pref_;
};

}  // namespace esphome::ratgdo
#endif
