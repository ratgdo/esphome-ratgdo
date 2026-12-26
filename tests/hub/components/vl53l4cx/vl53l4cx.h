#pragma once

#include "esphome/components/sensor/sensor.h"
#include "esphome/core/component.h"

namespace esphome::vl53l4cx {

class VL53L4CXSensor : public sensor::Sensor, public Component {};

}  // namespace esphome::vl53l4cx
