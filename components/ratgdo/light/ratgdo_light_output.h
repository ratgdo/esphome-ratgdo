#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/light/light_output.h"
#include "esphome/components/light/light_state.h"

namespace esphome::ratgdo {

class RATGDOLightOutput final : public light::LightOutput, public RATGDOClient {
 public:
  light::LightTraits get_traits() override;
  void write_state(light::LightState *state) override;

 protected:
  friend void publish_light_state(RATGDOLightOutput *output, light::LightState *light, LightState state);

  // Set by the first state from the opener; until then write_state() sends nothing, so the
  // light's restored state at boot does not switch the opener's light
  bool has_initial_state_ = false;
};

// The hub's light publisher, generated in __init__.py: shows the opener's light state on the light without
// sending it back to the opener
void publish_light_state(RATGDOLightOutput *output, light::LightState *light, LightState state);

}  // namespace esphome::ratgdo
