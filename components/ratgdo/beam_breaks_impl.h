#pragma once

// Definitions for BeamBreaks (beam_breaks.h), included once, by dry_contact_door_impl.h. The file that
// includes that one supplies TAG and the ESP_LOG macros.

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "beam_breaks.h"
#include "ratgdo_state.h"

#include <algorithm>
#include <cstdint>

namespace esphome::ratgdo::dry_contact {

inline bool BeamBreaks::check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, bool at_end,
                              bool closing) {
  if (at_end) {
    this->held_ = false;
  }
  const bool interrupted = this->check_gap_(gap_us);
  if (!awake || pulses == 0) {
    return false;  // a sleeping or fully blocked sensor is left to the zero-pulse check
  }
  if (interrupted && (closing || this->held_)) {
    return true;
  }
  if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT) {
    // The product fits in 32 bits, as the pulses are counted in 16. The sum of a block then fits too:
    // elapsed_ms is at least a check period
    this->sum_ += pulses * (OBSTRUCTION_CHECK_PERIOD * PULSE) / elapsed_ms;
    if (++this->checks_ == AVERAGE_CHECKS) {
      this->rate_ = this->sum_ / AVERAGE_CHECKS;
      this->sum_ = 0;
      this->checks_ = 0;
    }
  }
  return false;
}

inline bool BeamBreaks::check_gap_(uint32_t gap_us) {
  // 0 with no rate learned yet, or one too fast to be a sensor: then only a check without a pulse counts
  const uint32_t normal_gap_us = this->rate_ != 0 ? OBSTRUCTION_CHECK_PERIOD * 1000 * PULSE / this->rate_ : 0;
  const uint32_t limit_us =
      normal_gap_us != 0 ? normal_gap_us * REVERSAL_MULTIPLIER_X10 / 10 : OBSTRUCTION_CHECK_PERIOD * 1000;
  if (gap_us < limit_us) {
    return false;
  }
  this->loss_ms_ = std::min<uint32_t>((gap_us - normal_gap_us) / 1000, UINT16_MAX);
  return true;
}

}  // namespace esphome::ratgdo::dry_contact

#endif  // RATGDO_DRY_CONTACT_DOOR_IMPL
