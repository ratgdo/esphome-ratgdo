#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include <algorithm>
#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// Beam breaks on the obstruction pin, for an opener that reports nothing: whether a check of
// obstruction_loop() is one, and whether the opener reversed the door for it.
//
// The break: a gap of 3.5 times the normal one (REVERSAL_MULTIPLIER_X10) or more between two pulses,
// whichever check they are in, or since the last pulse. While the door closes it is a beam break, and the opener's
// reversal, once until the pin reads clear. After that reversal it stays one whatever the door does meanwhile (the
// opener's pause, its reversal, a close it makes on its own), until a check reads clear or the door
// reaches OPEN or CLOSED. A check without pulses, or before the sensor has settled awake, is left to the
// check for asleep or obstructed, so a sleeping sensor is never a beam break.
//
// The rate: the gap is compared with the rate learned for the sensor, the average of each block of
// AVERAGE_CHECKS clear checks. It is kept while the sensor sleeps.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // checks per block average, about 2 s
  // The gap that counts as the opener reversing the door: 3.5 times the normal gap learned for the sensor,
  // times 10 to stay in whole numbers. Lost pulses make a gap 2, 3, 4... times the normal one. A Genie
  // CM7600IC reversed at 4 times, and at 3 only some of the time
  static constexpr uint32_t REVERSAL_MULTIPLIER_X10 = 35;

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. at_end: the door is at OPEN or CLOSED; closing: it closes. gap_us: the longest gap
  // between two pulses, or since the last one
  bool check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, bool at_end, bool closing);

  // The opener reversed the door for the beam break
  void hold() { this->held_ = true; }
  bool held() const { return this->held_; }

  // The pin read clear. Not part of check(): it also ends a gap from while the sensor slept
  void break_over() {
    this->loss_ms_ = 0;
    this->counted_ = false;
    this->held_ = false;
  }
  // How long the beam was interrupted, going by the gap; 0: no gap was long enough
  uint16_t estimated_loss_ms() const { return this->loss_ms_; }
  // Counts the break as the opener's reversal: true once for each break, when a gap was long enough
  bool count_reversal() {
    if (this->loss_ms_ == 0 || this->counted_) {
      return false;
    }
    this->counted_ = true;
    return true;
  }

 private:
  static constexpr uint32_t PULSE = 256;  // rates and their sum are in 1/256 pulse per check period

  // Whether gap_us is long enough for the reversal. Takes the length of the interruption from it
  bool check_gap_(uint32_t gap_us);

  // The small members last: DryContactDoor's follow them without padding
  uint32_t rate_{0};     // learned, 0 until then
  uint32_t sum_{0};      // of the block average
  uint16_t loss_ms_{0};  // since the last clear check, 0: no gap was long enough
  uint8_t checks_{0};    // of the block average
  bool counted_{false};  // count_reversal() was true for this break
  bool held_{false};     // the opener reversed the door for this break
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
