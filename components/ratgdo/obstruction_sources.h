#pragma once

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// Security+ 1.0 shows an obstruction from either the beam pin or the opener's answer to the wall
// panel's 0x39 poll: OBSTRUCTED from either one wins, and CLEAR needs both. The opener's answer
// counts only while fresh. Free of ESPHome, so the host tests build it.
class __attribute__((packed)) ObstructionSources {
public:
    // How long the opener's OBSTRUCTED answer counts: polls come every 750 ms, 1500 ms behind a
    // queued door toggle (see the poll tests in test_secplus1.py)
    static constexpr uint32_t OPENER_FRESH_MS = 2000;

    // A beam pin reading: the state to show
    ObstructionState on_pin(bool obstructed)
    {
        this->pin_ = obstructed;
        return this->shown();
    }
    // The opener's answer to a 0x39 poll at now: the state to show
    ObstructionState on_opener(ObstructionState state, uint32_t now)
    {
        this->opener_ = state == ObstructionState::OBSTRUCTED;
        this->opener_ms_ = now;
        return this->shown();
    }
    // Drop the opener's answer once it is older than OPENER_FRESH_MS at now; whether it was dropped
    bool expire(uint32_t now)
    {
        if (!this->opener_ || now - this->opener_ms_ < OPENER_FRESH_MS) {
            return false;
        }
        this->opener_ = false;
        return true;
    }
    // The polls stopped: forget the opener's answer; whether one was held
    bool drop_opener()
    {
        const bool held = this->opener_;
        this->opener_ = false;
        return held;
    }
    ObstructionState shown() const { return this->pin_ || this->opener_ ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR; }

protected:
    uint32_t opener_ms_ { 0 }; // when the opener's last answer came
    uint8_t pin_ : 1 { 0 }; // the beam pin's last reading
    uint8_t opener_ : 1 { 0 }; // the opener's last polled answer was OBSTRUCTED
};

} // namespace esphome::ratgdo
