#pragma once

#include "../ratgdo.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"

#ifdef RATGDO_USE_DISTANCE_SENSOR
#include "esphome/components/vl53l4cx/vl53l4cx.h"

namespace esphome::ratgdo {

class RATGDODistanceSensor : public sensor::Sensor, public RATGDOClient, public Component {
public:
    explicit RATGDODistanceSensor(vl53l4cx::VL53L4CXSensor* source)
        : source_(source)
    {
    }
    void dump_config() override;
    void setup() override;

protected:
    vl53l4cx::VL53L4CXSensor* source_;
};

} // namespace esphome::ratgdo

#endif
