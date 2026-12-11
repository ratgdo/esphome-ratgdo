#pragma once

#include "ratgdo_sensor.h"

#ifdef RATGDO_USE_DISTANCE_SENSOR
#include "esphome/components/vl53l4cx/vl53l4cx.h"

namespace esphome::ratgdo {

class RATGDODistanceSensor : public RATGDOSensor {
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
