#pragma once

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// Security+ 1.0 shows an obstruction from either the beam pin or the opener's answer to the wall
// panel's 0x39 poll: OBSTRUCTED from either one wins, and CLEAR needs both. The opener's answer
// only counts while it is fresh: its age is checked on every obstruction check, whatever the pin
// shows (asleep, too few pulses), and a sync or a 0x37 panel taking over drops it at once, so an
// opener that stops answering cannot leave a stale OBSTRUCTED. Free of ESPHome, so the host tests
// build it; DoorControl feeds it and publishes what it returns.
class __attribute__((packed)) ObstructionSources {
public:
    // How long the opener's OBSTRUCTED answer counts. The emulated panel asks for it about once a
    // poll cycle (38, 3A, 39, 250 ms apart: 750 ms). A byte waiting in the transmit queue takes
    // the next slot ahead of the poll: a door toggle (press, release, status query) stretches
    // the gap to 1500 ms. 2 s covers that; a second toggle mashed right behind stretches it to
    // 2250 ms, and for that moment the pin alone decides, as it did before the opener counted.
    // Checked on every obstruction check (OBSTRUCTION_CHECK_PERIOD, 50 ms).
    static constexpr uint32_t OPENER_FRESH_MS = 2000;

    // A beam pin reading at now: the state to show
    ObstructionState on_pin(bool obstructed, uint32_t now)
    {
        this->pin_ = obstructed;
        this->expire(now);
        return this->shown();
    }
    // Drop the opener's answer once it is older than OPENER_FRESH_MS at now. Whether it was
    // dropped, so the caller knows to publish again (the pin's last reading)
    bool expire(uint32_t now)
    {
        if (!this->opener_ || now - this->opener_ms_ < OPENER_FRESH_MS) {
            return false;
        }
        this->opener_ = false;
        return true;
    }
    // The opener's answer to a 0x39 poll at now; one not polled every cycle (behind a 0x37 panel)
    // never counts here: the state to show
    ObstructionState on_opener(ObstructionState state, bool polled, uint32_t now)
    {
        this->opener_ = polled && state == ObstructionState::OBSTRUCTED;
        this->opener_ms_ = now;
        return this->shown();
    }
    // The polls stopped: forget the opener's answer. Whether one was held, so the caller knows to
    // publish again
    bool drop_opener()
    {
        const bool held = this->opener_;
        this->opener_ = false;
        return held;
    }
    ObstructionState shown() const { return obstruction_either_source(this->pin_, this->opener_); }

protected:
    uint32_t opener_ms_ { 0 }; // when the opener's last answer came
    uint8_t pin_ : 1 { 0 }; // the beam pin's last reading
    uint8_t opener_ : 1 { 0 }; // the opener's last polled answer was OBSTRUCTED
};

} // namespace esphome::ratgdo
