#pragma once

#include "../ratgdo.h"
#include "../ratgdo_state.h"
#include "esphome/components/lock/lock.h"

namespace esphome::ratgdo {

class RATGDOLock : public lock::Lock, public RATGDOClient {
public:
    // Called by the hub: it subscribes on_lock_state() and prints this from its dump_config()
    void dump_child_config();

    void on_lock_state(LockState state);
    void control(const lock::LockCall& call) override;
};

} // namespace esphome::ratgdo
