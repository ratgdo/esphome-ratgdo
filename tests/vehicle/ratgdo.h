#pragma once
// Stand-in for components/ratgdo/ratgdo.h for host tests of HubVehicle (hub_vehicle.{h,cpp}).

#include "hub_vehicle.h"
#include "observable.h"
#include "ratgdo_state.h"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <vector>

namespace esphome::ratgdo {

class RATGDOComponent : public HubVehicle {
 public:
  struct Timer {
    uint32_t id;
    uint32_t due;
    std::function<void()> fn;
  };

  SingleObservable<DoorState, false> door_state{DoorState::UNKNOWN};

  void set_timeout(uint32_t id, uint32_t delay_ms, std::function<void()> fn) {
    this->cancel_timeout(id);
    this->timers_.push_back({id, this->now_ + delay_ms, std::move(fn)});
  }

  void cancel_timeout(uint32_t id) {
    this->timers_.erase(
        std::remove_if(this->timers_.begin(), this->timers_.end(), [id](const Timer &t) { return t.id == id; }),
        this->timers_.end());
  }

  void advance(uint32_t ms) {
    const uint32_t target = this->now_ + ms;
    for (;;) {
      auto next = std::min_element(this->timers_.begin(), this->timers_.end(),
                                   [](const Timer &a, const Timer &b) { return a.due < b.due; });
      if (next == this->timers_.end() || next->due > target) {
        break;
      }
      this->now_ = next->due;
      auto fn = std::move(next->fn);
      this->timers_.erase(next);
      fn();
    }
    this->now_ = target;
  }

  void feed_distance(int16_t distance) { this->vehicle_distance_(distance); }

 private:
  uint32_t now_{0};
  std::vector<Timer> timers_;
};

}  // namespace esphome::ratgdo
