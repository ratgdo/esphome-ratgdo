#pragma once
// Stand-in for ESPHome's sensor: keeps the last value published

namespace esphome::sensor {

class Sensor {
 public:
  float shown{-1};
  void publish_state(float value) { this->shown = value; }
};

}  // namespace esphome::sensor
