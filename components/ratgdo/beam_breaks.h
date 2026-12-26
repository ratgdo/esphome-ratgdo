#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include <algorithm>
#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// Beam breaks on the obstruction pin, for an opener that reports nothing: whether a check of
// obstruction_loop() is one, and whether the opener reversed the door for it.
//
// The break: while the door closes, a gap of 3.5 times the normal one (REVERSAL_MULTIPLIER_X10) or more
// between two pulses, whichever check they are in, or since the last pulse. It is the opener's reversal,
// once, and the break lasts until a check reads clear, whatever the door does meanwhile. A check without
// pulses, or before the sensor has settled awake, is left to the check for asleep or obstructed.
//
// The normal gap: that of the average rate of AVERAGE_CHECKS clear checks in a row. Nothing is learned while
// the sensor sleeps or shows an obstruction. A check with a long gap teaches only when its pulses are evenly
// spaced: that is a slower sensor, not an interrupted beam.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // about 2 s
  // The gap that counts as the opener reversing the door: 3.5 times the normal gap learned for the sensor,
  // times 10 to stay in whole numbers. Lost pulses make a gap 2, 3, 4... times the normal one. A Genie
  // CM7600IC reversed at 4 times, and at 3 only some of the time
  static constexpr uint32_t REVERSAL_MULTIPLIER_X10 = 35;

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. gap_us: the longest gap between two pulses, or since the last one. closing: the door closes.
  // obstructed: the sensor shows an obstruction
  bool check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, bool closing, bool obstructed);

  // The pin read blocked: whether that is the opener's reversal, true once for each break. A break that
  // began while the door was not closing is none, also when the door closes later
  bool infer_reversal(bool closing) {
    if (this->loss_ms_ == 0 || this->handled_ != Handled::NO) {
      return false;
    }
    this->handled_ = Handled::NO_REVERSAL;
    return closing;
  }
  // The opener reversed the door for the break
  void reversed() { this->handled_ = Handled::REVERSAL; }
  // While the break that is taken as the opener's reversal lasts
  bool reversal_inferred() const { return this->handled_ == Handled::REVERSAL; }
  // The pin read clear. Not part of check(): it also ends a gap from while the sensor slept
  void break_over() {
    this->loss_ms_ = 0;
    this->handled_ = Handled::NO;
  }
  // How long the beam was interrupted, going by the gap; 0: no gap was long enough
  uint16_t estimated_loss_ms() const { return this->loss_ms_; }

 private:
  enum class Handled : uint8_t { NO, NO_REVERSAL, REVERSAL };
  static constexpr uint32_t PULSE = 256;  // rates and their sum are in 1/256 pulse per check period

  // Whether gap_us is long enough for a break. Takes the length of the interruption from it
  bool check_gap_(uint32_t gap_us);
  // Adds a check's rate to the average
  void learn_(uint32_t rate);
  void start_average_() {
    this->sum_ = 0;
    this->checks_ = 0;
  }

  // The small members last: DryContactDoor's follow them without padding
  uint32_t rate_{0};     // learned, 0 until then
  uint32_t sum_{0};      // of the average
  uint16_t loss_ms_{0};  // since the last clear check, 0: no gap was long enough
  uint8_t checks_{0};    // in the average
  Handled handled_{Handled::NO};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
