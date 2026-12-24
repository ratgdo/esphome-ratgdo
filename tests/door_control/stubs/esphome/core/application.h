#pragma once
#include <cstdint>

namespace esphome {

// Runs what observable.h defers at once, not from the main loop
struct Application {
  struct Scheduler {
    template<typename F> void set_timeout(const void *self, uint32_t timeout, F &&fn) { fn(); }
  } scheduler;
};
inline Application App;

}  // namespace esphome
