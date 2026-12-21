#pragma once
// Stand-in for ESPHome's lock.h: the states, a LockCall that only carries a state, and a Lock that
// records each publish_state() for the test.
#include <cstdint>
#include <vector>

#include "esphome/core/optional.h"

namespace esphome::lock {

enum LockState : uint8_t {
    LOCK_STATE_NONE = 0,
    LOCK_STATE_LOCKED = 1,
    LOCK_STATE_UNLOCKED = 2,
    LOCK_STATE_JAMMED = 3,
    LOCK_STATE_LOCKING = 4,
    LOCK_STATE_UNLOCKING = 5,
    LOCK_STATE_OPENING = 6,
    LOCK_STATE_OPEN = 7,
};

class LockCall {
public:
    optional<LockState> state_;
    const optional<LockState>& get_state() const { return this->state_; }
};

class Lock {
public:
    virtual ~Lock() = default;
    LockState state { LOCK_STATE_NONE };
    std::vector<LockState> published;
    void publish_state(LockState state)
    {
        this->state = state;
        this->published.push_back(state);
    }
    virtual void control(const LockCall& call) = 0;
};

} // namespace esphome::lock
