#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/light/light_output.h"
#include "esphome/components/light/light_state.h"

namespace esphome::ratgdo {

class RATGDOLightOutput : public light::LightOutput, public RATGDOClient {
public:
    light::LightTraits get_traits() override;
    void write_state(light::LightState* state) override;
    void setup_state(light::LightState* state) override;

protected:
    friend void publish_light_state(RATGDOLightOutput* output, LightState state);

    light::LightState* light_state_ { nullptr };
    // Set by the first state from the opener; until then write_state() sends nothing, so the
    // light's restored state at boot does not switch the opener's light
    bool has_initial_state_ = false;
};

// Shows the opener's light state on the light without sending it back to the opener
inline void set_light_values(light::LightState* light, LightState state)
{
    bool is_on = state == LightState::ON;
    light->current_values.set_state(is_on);
    light->remote_values.set_state(is_on);
    light->publish_state();
}

// The hub's light publisher, generated in __init__.py
inline void publish_light_state(RATGDOLightOutput* output, LightState state)
{
    if (output->light_state_) {
        output->has_initial_state_ = true;
        set_light_values(output->light_state_, state);
    }
}

// Logs the light's config from the hub's dump_config()
void log_ratgdo_light(const char* TAG);

} // namespace esphome::ratgdo
