#pragma once

#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "ratgdo_state.h"
#include "short_time.h"

#include <algorithm>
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
  // the door's obstruction_check() (door_control.h), which returns whether the sensor read asleep
  template<typename Door> void loop(uint32_t now, Door &door) {
    const uint16_t elapsed_ms = this->last_check_ms_.age(now);
    if (elapsed_ms <= OBSTRUCTION_CHECK_PERIOD) {
      return;
    }
    const uint32_t pulses = this->low_pulses_;  // read the ISR's count once
    const bool awake = now - this->last_asleep_ms_ > ASLEEP_SETTLE_MS;
#ifdef PROTOCOL_DRYCONTACT
    const uint32_t gap_us = this->take_gap_us_();
#else
    const uint32_t gap_us = 0;  // not timed
#endif
    if (door.obstruction_check(pulses, elapsed_ms, gap_us, awake, now, [this] { return this->line_high_(); })) {
      this->last_asleep_ms_ = now;
    }
    this->last_check_ms_.set(now);
    this->low_pulses_ = 0;
  }

 private:
  static void isr(ObstructionInput *arg);

  // No pin reads low, as asleep
  bool line_high_() const { return this->pin_ != nullptr && this->pin_->digital_read(); }

#ifdef PROTOCOL_DRYCONTACT
  // The longest gap between two pulses, the second since the last check, or since the last pulse. Timed
  // for dry contact only, the one protocol whose beam_break() uses it
  uint32_t take_gap_us_() {
    const uint32_t longest_us = this->longest_gap_us_;
    this->longest_gap_us_ = 0;
    const uint32_t last_us = this->last_pulse_us_;  // read before the time: a pulse may come between
    return std::max(longest_us, micros() - last_us);
  }
  volatile uint32_t last_pulse_us_{0};
  volatile uint32_t longest_gap_us_{0};
#endif
  volatile uint16_t low_pulses_{0};  // since the last check
  ShortTime last_check_ms_;
  uint32_t last_asleep_ms_{0};
  InternalGPIOPin *pin_{nullptr};  // null with input_obst_pin: none
};

}  // namespace esphome::ratgdo
