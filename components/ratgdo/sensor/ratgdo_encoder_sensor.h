#pragma once

#include "../ratgdo.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"

#ifdef RATGDO_USE_ENCODER

namespace esphome::ratgdo {

// Stays a component so it hands itself to the hub from setup(), as before: setup_encoder_sensor() makes the
// preference the calibration is loaded from and saved to, and on ESP8266 a saved value's slot follows the
// order preferences are made in. The generated set_encoder_sensor() made one before it and only takes a slot.
class RATGDOEncoderSensor : public sensor::Sensor, public RATGDOClient, public Component {
public:
    void dump_config() override;
    void setup() override;
};

} // namespace esphome::ratgdo

#endif
