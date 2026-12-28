#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/lock/lock.h"

namespace esphome::ratgdo {

class RATGDOLock final : public lock::Lock, public RATGDOClient {
 public:
  void control(const lock::LockCall &call) override {
    // LockCall::perform() clears a state the traits do not support and still calls control()
    const auto &state = call.get_state();
    if (!state.has_value() || (*state != lock::LOCK_STATE_LOCKED && *state != lock::LOCK_STATE_UNLOCKED)) {
      return;
    }
    this->parent_->set_lock(*state == lock::LOCK_STATE_LOCKED);
    this->publish_state(*state);
  }
};

// Called from the generated lock publisher; an unknown state publishes nothing
inline void publish_lock_state(lock::Lock *lock, LockState state) {
  if (state == LockState::UNKNOWN) {
    return;
  }
  lock->publish_state(state == LockState::LOCKED ? lock::LOCK_STATE_LOCKED : lock::LOCK_STATE_UNLOCKED);
}

}  // namespace esphome::ratgdo
