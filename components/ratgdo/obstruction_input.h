#pragma once

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo {

// The obstruction sensor's pin: an interrupt counts its low pulses, which loop() hands over for a check
// every OBSTRUCTION_CHECK_PERIOD. What a check shows is DoorControl's (obstruction_check()). Held by
// value in RATGDOComponent
//
// The sensor has 3 states: clear (high with a low pulse every 7 ms), obstructed (high) and asleep (low).
// The changes between awake and asleep are tricky: the voltage drops slowly when it falls asleep, and is
// high without pulses when it wakes up
class ObstructionInput {
 public:
  void set_pin(InternalGPIOPin *pin) { this->pin_ = pin; }
  InternalGPIOPin *pin() const { return this->pin_; }
  // Here, not in the .cpp: only the hub's setup() calls it, and a call costs flash
  void setup() {
    if (this->pin_ == nullptr) {
      return;
    }
    // Pull-up and inversion come from the pin config, so the interrupt edge follows it too
    this->pin_->setup();
    this->pin_->attach_interrupt(ObstructionInput::isr, this, gpio::INTERRUPT_FALLING_EDGE);
  }

  // Once more than OBSTRUCTION_CHECK_PERIOD has passed since the last check, calls
  // check(pulses, elapsed_ms, awake, line_high), which returns whether the sensor read asleep. awake: it
  // has not for the last ASLEEP_SETTLE_MS; line_high() reads the line
  template<typename Check> void loop(uint32_t now, Check &&check) {
    const uint32_t elapsed_ms = now - this->last_check_ms_;
    if (elapsed_ms <= OBSTRUCTION_CHECK_PERIOD) {
      return;
    }
    const uint32_t pulses = this->low_pulses_;  // read the ISR's count once
    const bool awake = now - this->last_asleep_ms_ > ASLEEP_SETTLE_MS;
    if (check(pulses, elapsed_ms, awake, [this] { return this->line_high_(); })) {
      this->last_asleep_ms_ = now;
    }
    this->last_check_ms_ = now;
    this->low_pulses_ = 0;
  }

 private:
  static void isr(ObstructionInput *arg);

  // No pin (input_obst_pin: none) reads low, as asleep
  bool line_high_() const { return this->pin_ != nullptr && this->pin_->digital_read(); }

  volatile uint32_t low_pulses_{0};  // since the last check
  uint32_t last_check_ms_{0};
  uint32_t last_asleep_ms_{0};
  InternalGPIOPin *pin_{nullptr};  // null with input_obst_pin: none
};

}  // namespace esphome::ratgdo
