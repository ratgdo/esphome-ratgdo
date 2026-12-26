#pragma once

// Definitions for BeamBreaks (beam_breaks.h), included once, by dry_contact_door_impl.h. The file that
// includes that one supplies TAG and the ESP_LOG macros.

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "beam_breaks.h"
#include "ratgdo_state.h"

#include <algorithm>
#include <cinttypes>

namespace esphome::ratgdo::dry_contact {

inline bool BeamBreaks::check(uint32_t pulses, uint32_t elapsed_ms, bool awake, bool at_end, bool closing) {
  const uint32_t gap_us = this->gap_us_;
  this->gap_us_ = 0;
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
  // The product fits in 32 bits, as the pulses are counted in 16. The sum of a block then fits too:
  // elapsed_ms is at least a check period
  const uint32_t rate = pulses * (OBSTRUCTION_CHECK_PERIOD * PULSE) / elapsed_ms;
  if (!held && !closing) {
    this->clear_low_run_();
  } else if (this->rate_ > 0) {
    const bool low = this->check_low_(rate, held);
    if ((closing && this->check_gap_(gap_us)) || low) {
      return true;
    }
  }
  if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
    this->hold_left_ms_ = 0;  // the beam is clear, also with no rate learned yet
    this->sum_ += rate;
    if (++this->checks_ == AVERAGE_CHECKS) {
      this->set_rate_(this->sum_ / AVERAGE_CHECKS);
    }
  }
  return false;
}

inline uint32_t BeamBreaks::blocked_ms_in_(uint32_t pulses, uint32_t elapsed_ms) const {
  const uint32_t whole_pulses = this->rate_ / PULSE;  // rounded down: a few ms a check too short
  // With no rate learned yet only a check without a pulse counts: the product is 0 or at least elapsed_ms
  const uint32_t seen_ms = whole_pulses != 0 ? pulses * OBSTRUCTION_CHECK_PERIOD / whole_pulses : pulses * elapsed_ms;
  return seen_ms < elapsed_ms ? elapsed_ms - seen_ms : 0;
}

inline bool BeamBreaks::check_gap_(uint32_t gap_us) {
  const uint32_t period_us = OBSTRUCTION_CHECK_PERIOD * 1000 * PULSE / this->rate_;
  if (gap_us <= period_us * GAP_PERIODS_X2 / 2) {
    return false;
  }
  this->gap_break_ = true;
  if (this->blocked_ms_ != COUNTED) {
    // Less the period that is there without a break
    this->blocked_ms_ = std::min<uint32_t>((gap_us - period_us) / 1000, COUNTED - 1);
  }
  return true;
}

inline bool BeamBreaks::check_low_(uint32_t rate, bool held) {
  // After a low check the next one has to read a pulse above the threshold to be clear, so a rate
  // sitting on it does not report and clear on every other check
  const bool low = rate + MARGIN < this->rate_ + (this->low_history_ & 1) * PULSE;
  this->low_history_ = ((this->low_history_ << 1) | low) & ((1UL << SLOWER_WINDOW) - 1);
  if (this->low_history_ == 0) {
    this->clear_low_run_();  // no beam break in the window: the run, if any, is over
  }
  if (!low) {
    return false;
  }
  if (!held) {
    this->low_sum_ += rate;
    this->low_checks_++;
    // Counted here: on ESP8266 __builtin_popcount() is a library function in IRAM
    uint8_t lows = 0;
    for (uint32_t history = this->low_history_; history != 0; history &= history - 1) {
      lows++;
    }
    if (lows < SLOWER_CHECKS) {
      return true;
    }
    // Low for longer than anyone takes to walk through the beam: the sensor pulses slower than the
    // rate learned at rest. Its rate is that of this run's low checks, without the clear ones between
    const uint32_t slower = this->low_sum_ / this->low_checks_;
    if (slower >= OBSTRUCTION_PULSES_LOWER_LIMIT * PULSE + MARGIN) {
      this->clear_low_run_();
      this->set_rate_(slower);
      ESP_LOGD(TAG, "Obstruction sensor pulses slower than learned, %" PRIu32 " per check", slower / PULSE);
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
