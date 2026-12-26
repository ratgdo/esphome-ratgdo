#pragma once

// Definitions for BeamBreaks (beam_breaks.h), included once, by dry_contact_door_impl.h

#ifdef RATGDO_DRY_CONTACT_DOOR_IMPL

#include "beam_breaks.h"
#include "ratgdo_state.h"

#include <algorithm>
#include <cstdint>

namespace esphome::ratgdo::dry_contact {

inline bool BeamBreaks::check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, bool closing,
                              bool obstructed) {
  const bool interrupted = this->check_gap_(gap_us);
  if (!awake || pulses == 0) {
    this->start_average_();
    return false;  // a sleeping or fully blocked sensor is left to the zero-pulse check
  }
  // No gap is twice the check's own average or more. Asked of a long gap only: a clear beam's uneven pulses can
  // miss it, and have to teach too
  const bool even = gap_us < 2 * 1000 * elapsed_ms / pulses;
  if (pulses > OBSTRUCTION_PULSES_LOWER_LIMIT && !obstructed && (!interrupted || even)) {
    // The product fits in 32 bits, as the pulses are counted in 16
    this->learn_(pulses * (OBSTRUCTION_CHECK_PERIOD * PULSE) / elapsed_ms);
  } else {
    this->start_average_();
  }
  return interrupted && (closing || this->handled_ >= Handled::REVERSAL);
}

inline void BeamBreaks::learn_(uint32_t rate) {
  this->sum_ += rate;  // fits in 32 bits: a check takes at least a check period
  if (++this->checks_ == AVERAGE_CHECKS) {
    this->rate_ = this->sum_ / AVERAGE_CHECKS;
    this->start_average_();
  }
}

inline bool BeamBreaks::check_gap_(uint32_t gap_us) {
  // 0 with no rate learned yet, or one too fast to be a sensor: then a gap of a whole check period counts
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
