#pragma once

#include "ratgdo_sensor.h"

#ifdef RATGDO_USE_DISTANCE_SENSOR

namespace esphome::ratgdo {

class RATGDODistanceSensor : public RATGDOSensor {
public:
    void dump_config() override;
    void setup() override;
    void set_source(sensor::Sensor* source) { this->source_ = source; }

protected:
    sensor::Sensor* source_;
};

} // namespace esphome::ratgdo

#endif
