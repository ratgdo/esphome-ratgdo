#pragma once
// Stand-in for ESPHome's binary sensor: every state published reaches the callback, a repeated one too

#include <functional>
#include <utility>

namespace esphome::binary_sensor {

class BinarySensor {
 public:
  bool state{false};
  void add_on_state_callback(std::function<void(bool)> &&callback) { this->callback_ = std::move(callback); }
  void publish_state(bool value) {
    this->state = value;
    if (this->callback_) {
      this->callback_(value);
    }
  }

 private:
  std::function<void(bool)> callback_;
};

}  // namespace esphome::binary_sensor
