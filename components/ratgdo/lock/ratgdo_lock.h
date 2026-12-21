#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/lock/lock.h"

namespace esphome::ratgdo {

class RATGDOLock : public lock::Lock, public RATGDOClient {
public:
    void control(const lock::LockCall& call) override
    {
        // LockCall::perform() clears a state the traits do not support and still calls control()
        if (!call.get_state().has_value()) {
            return;
        }
        auto state = *call.get_state();

        if (state == lock::LockState::LOCK_STATE_LOCKED) {
            this->parent_->lock();
        } else if (state == lock::LockState::LOCK_STATE_UNLOCKED) {
            this->parent_->unlock();
        }

        this->publish_state(state);
    }
};

// Called from the generated lock publisher; an unknown state publishes nothing
inline void publish_lock_state(lock::Lock* lock, LockState state)
{
    if (state == LockState::UNKNOWN) {
        return;
    }
    lock->publish_state(state == LockState::LOCKED ? lock::LOCK_STATE_LOCKED : lock::LOCK_STATE_UNLOCKED);
}

} // namespace esphome::ratgdo
