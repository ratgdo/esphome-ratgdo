#pragma once

// Definitions for BeamBreaks (beam_breaks.h), included once, by dry_contact_door_impl.h. The file that
// includes that one supplies TAG and the ESP_LOG macros.

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "beam_breaks.h"
#include "ratgdo_state.h"

#include <algorithm>

namespace esphome::ratgdo::dry_contact {

inline bool BeamBreaks::check(uint32_t pulses, uint32_t elapsed_ms, bool awake, bool at_end, bool closing) {
  if (at_end) {
    this->hold_left_ms_ = 0;
  }
  const bool held = this->held();
  this->hold_left_ms_ -= std::min<uint32_t>(this->hold_left_ms_, elapsed_ms);
  this->blocked_for_(this->blocked_ms_in_(pulses, elapsed_ms));
  if (!awake || pulses == 0) {
    // A sleeping or fully blocked sensor is left to the zero-pulse check
    this->clear_low_run_();
    return false;
  }
  const float pulses_per_check = static_cast<float>(pulses) * OBSTRUCTION_CHECK_PERIOD / elapsed_ms;
  if (!held && !closing) {
    this->clear_low_run_();
  } else if (this->rate_ > 0 && this->check_low_(pulses_per_check, held)) {
    return true;
  }
  if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
    this->hold_left_ms_ = 0;  // the beam is clear, also with no rate learned yet
    this->sum_ += pulses_per_check;
    if (++this->checks_ == AVERAGE_CHECKS) {
      this->set_rate_(this->sum_ / AVERAGE_CHECKS);
    }
  }
  return false;
}

inline uint32_t BeamBreaks::blocked_ms_in_(uint32_t pulses, uint32_t elapsed_ms) const {
  const uint32_t rate = this->rate_;  // whole pulses: a few ms a check too short
  // With no rate learned yet only a check without a pulse counts: the product is 0 or at least elapsed_ms
  const uint32_t seen_ms = rate != 0 ? pulses * OBSTRUCTION_CHECK_PERIOD / rate : pulses * elapsed_ms;
  return seen_ms < elapsed_ms ? elapsed_ms - seen_ms : 0;
}

inline bool BeamBreaks::check_low_(float pulses_per_check, bool held) {
  // After a low check the next one has to read a pulse above the threshold to be clear, so a rate
  // sitting on it does not report and clear on every other check
  const bool low = pulses_per_check < this->rate_ - MARGIN + (this->low_history_ & 1);
  this->low_history_ = ((this->low_history_ << 1) | low) & ((1UL << SLOWER_WINDOW) - 1);
  if (this->low_history_ == 0) {
    this->clear_low_run_();  // no beam break in the window: the run, if any, is over
  }
  if (!low) {
    return false;
  }
  if (!held) {
    this->low_sum_ += pulses_per_check;
    this->low_checks_++;
    if (__builtin_popcount(this->low_history_) < SLOWER_CHECKS) {
      return true;
    }
    // Low for longer than anyone takes to walk through the beam: the sensor pulses slower than the
    // rate learned at rest. Its rate is that of this run's low checks, without the clear ones between
    const float slower = this->low_sum_ / this->low_checks_;
    if (slower >= OBSTRUCTION_PULSES_LOWER_LIMIT + MARGIN) {
      this->clear_low_run_();
      this->set_rate_(slower);
      ESP_LOGD(TAG, "Obstruction sensor pulses slower than learned, %.1f per check", this->rate_);
      return false;
    }
  }
  // Held, or too few pulses to learn as a rate: still a beam break, and the run starts over
  this->clear_low_run_();
  this->low_history_ = 1;  // this check was low, which makes the next one's threshold a pulse higher
  return true;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_DOOR_IMPL
