#pragma once

#include "../ratgdo.h"
#include "esphome/components/lock/lock.h"

namespace esphome::ratgdo {

// Publishing the opener's lock state and logging the config are generated in __init__.py
class RATGDOLock : public lock::Lock, public RATGDOClient {
public:
    void control(const lock::LockCall& call) override
    {
        auto state = *call.get_state();

        if (state == lock::LockState::LOCK_STATE_LOCKED) {
            this->parent_->lock();
        } else if (state == lock::LockState::LOCK_STATE_UNLOCKED) {
            this->parent_->unlock();
        }

        this->publish_state(state);
    }
};

} // namespace esphome::ratgdo
