#include "ratgdo_distance_sensor.h"

#ifdef RATGDO_USE_DISTANCE_SENSOR
#include <cmath>

#include "../common.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.sensor");
static constexpr int16_t MAX_DISTANCE = 4500; // reported when no target is in range

void RATGDODistanceSensor::setup()
{
    this->source_->add_on_state_callback([this](float meters) {
        if (std::isnan(meters)) {
            // A sensor that stopped answering also reads NaN; keep the last distance then, as the old driver did.
            // vl53l4cx sets its warning before that NaN and clears it before publishing each good frame.
            if (this->source_->status_has_warning())
                return;
            ESP_LOG_DISTANCE(TAG, "Distance measurement: no target, %dmm", MAX_DISTANCE);
            this->parent_->set_distance_measurement(MAX_DISTANCE);
            return;
        }
        int16_t distance = static_cast<int16_t>(lroundf(meters * 1000.0f));
        ESP_LOG_DISTANCE(TAG, "Distance measurement: %dmm", distance);
        this->parent_->set_distance_measurement(distance);
    });
    this->parent_->subscribe_distance_measurement([this](int16_t value) {
        this->publish_state(value);
    });
}

void RATGDODistanceSensor::dump_config()
{
    RATGDOSensor::dump_config();
    ESP_LOGCONFIG(TAG, "  Type: Distance");
}

} // namespace esphome::ratgdo

#endif
