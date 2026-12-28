#include "ratgdo_light_output.h"

namespace esphome::ratgdo {

using namespace esphome::light;

void publish_light_state(RATGDOLightOutput *output, light::LightState *light, LightState state) {
  output->has_initial_state_ = true;
  light::LightColorValues values = light->remote_values;
  values.set_state(state == LightState::ON);
  // Not taken while a command is about to go out, which then decides
  light->set_external_state(values);
}

LightTraits RATGDOLightOutput::get_traits() {
  auto traits = LightTraits();
  traits.set_supported_color_modes({light::ColorMode::ON_OFF});
  return traits;
}

void RATGDOLightOutput::write_state(light::LightState *state) {
  if (!this->has_initial_state_)
    return;
  bool binary;
  state->current_values_as_binary(&binary);
  this->parent_->set_light(binary);
}

}  // namespace esphome::ratgdo
