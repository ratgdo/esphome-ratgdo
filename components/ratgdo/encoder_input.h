#pragma once

#include "esphome/core/defines.h"

#ifdef RATGDO_USE_ENCODER

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"

#include <cstdint>

namespace esphome::ratgdo {

// The door encoder's two pins: an interrupt on every edge turns them into steps, which loop() takes
// every DRAIN_MS. What the steps mean is EncoderTracker's (encoder_tracker.h). Held by value in
// RATGDOComponent
class EncoderInput {
public:
    void set_pin_a(InternalGPIOPin* pin) { this->pin_a_ = pin; }
    void set_pin_b(InternalGPIOPin* pin) { this->pin_b_ = pin; }
    void setup();
    // The steps since the last time it gave any: 0 for none, or within DRAIN_MS of the last look
    int16_t take_steps();

private:
    static constexpr uint32_t DRAIN_MS = 100; // debounces the encoder signals

    static void IRAM_ATTR HOT isr_(EncoderInput* arg);

    volatile int16_t delta_ { 0 };
    volatile uint8_t prev_state_ { 0 };
    // Signed net accumulator for ISR-level step filtering.
    // Accumulates +1/-1 per valid quadrature transition; emits a verified step
    // to delta_ when the sum reaches ±4. Using a net sum (rather than a
    // consecutive-count reset-on-reversal) means a single stray wrong-direction
    // transition from noise delays the next emission by 2 counts
    volatile int8_t cycle_count_ { 0 };
    ISRInternalGPIOPin isr_pin_a_;
    ISRInternalGPIOPin isr_pin_b_;
    uint32_t last_drain_ms_ { 0 };
    InternalGPIOPin* pin_a_ { nullptr };
    InternalGPIOPin* pin_b_ { nullptr };
};

} // namespace esphome::ratgdo

#endif // RATGDO_USE_ENCODER
