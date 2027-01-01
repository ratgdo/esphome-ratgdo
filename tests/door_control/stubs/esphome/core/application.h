#pragma once
// Stand-in for ESPHome's application.h: what the saved values' search asks.

namespace esphome {

struct Application {
  bool setup_complete{false};
  bool is_setup_complete() const { return this->setup_complete; }
};
inline Application App;

}  // namespace esphome
