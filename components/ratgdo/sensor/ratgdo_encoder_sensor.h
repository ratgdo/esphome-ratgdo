#pragma once

#include "../ratgdo.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"

#ifdef RATGDO_USE_ENCODER

namespace esphome::ratgdo {

// Stays a component so it hands itself to the hub from setup(), as before: set_encoder_sensor() makes the
// calibration preference, and on ESP8266 a saved value's slot follows the order preferences are made in.
class RATGDOEncoderSensor : public sensor::Sensor, public RATGDOClient, public Component {
public:
    void dump_config() override;
    void setup() override;
};

} // namespace esphome::ratgdo

#endif
