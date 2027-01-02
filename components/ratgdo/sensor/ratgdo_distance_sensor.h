#pragma once

#include "../ratgdo.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/core/defines.h"

#ifdef RATGDO_USE_DISTANCE_SENSOR
#include "esphome/components/vl53l4cx/vl53l4cx.h"

namespace esphome::ratgdo {

class RATGDODistanceSensor final : public sensor::Sensor, public RATGDOClient {
 public:
  explicit RATGDODistanceSensor(vl53l4cx::VL53L4CXSensor *source) : source_(source) {}
  // From the hub's setup(): takes the source's readings from then on
  void setup();

 protected:
  vl53l4cx::VL53L4CXSensor *source_;
};

}  // namespace esphome::ratgdo

#endif
