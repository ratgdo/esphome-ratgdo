#include "ratgdo_light_output.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

using namespace esphome::light;

void log_ratgdo_light(const char* TAG)
{
    ESP_LOGCONFIG(TAG, "  RATGDO Light");
}

void RATGDOLightOutput::setup_state(light::LightState* light_state)
{
    this->light_state_ = light_state;
    set_light_values(light_state, this->parent_->get_light_state());
}

LightTraits RATGDOLightOutput::get_traits()
{
    auto traits = LightTraits();
    traits.set_supported_color_modes({ light::ColorMode::ON_OFF });
    return traits;
}

void RATGDOLightOutput::write_state(light::LightState* state)
{
    if (!this->has_initial_state_)
        return;
    bool binary;
    state->current_values_as_binary(&binary);
    if (binary) {
        this->parent_->light_on();
    } else {
        this->parent_->light_off();
    }
}

} // namespace esphome::ratgdo
