#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include <algorithm>
#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// Beam breaks on the obstruction pin, for an opener that reports nothing: whether a check of
// obstruction_loop() is one, and whether a break lasted long enough that the opener reversed the door.
//
// The rate: while the door is closing, a check more than MARGIN below the rate learned for the
// sensor is a beam break. Someone walking through still leaves a few pulses, so the check for no pulses
// misses it, while the opener reverses the door. The rate is the average of each block of AVERAGE_CHECKS
// clear checks, so at rest and while opening it follows a sensor that slows down. It is kept while the
// sensor sleeps. A check without pulses, or before the sensor has settled awake, is left to the check
// for asleep or obstructed, so a sleeping sensor is never a beam break.
//
// A sensor that slows down just before a close reads as a beam break for SLOWER_CHECKS (about 1 s);
// then its rate is learned from those checks alone. A partial blockage that long looks the same and is
// learned too, so its report clears, but never as a rate so low that no later check could be below it:
// those checks stay beam breaks.
//
// The hold: after a beam break the opener reversed for (hold()), low checks stay beam breaks and teach
// no slower rate, whatever the door does meanwhile (the opener's pause, its reversal, a close it makes
// on its own), until a check reads clear, the door reaches OPEN or CLOSED, or HOLD_MS pass. A sensor
// that slowed down during the close is learned after that.
//
// The reversal: an opener reverses the door for a break too short for a check's pulse count to show, or
// split between two checks, so the gap between two pulses decides it, whichever check the pulses are in.
// A gap of 3.5 times the normal one (REVERSAL_MULTIPLIER_X10) or more is the opener's reversal, once until
// the pin reads clear.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // checks per block average, about 2 s
  static constexpr uint16_t HOLD_MS = 30000;
  // The gap that counts as the opener reversing the door: 3.5 times the normal gap learned for the sensor,
  // times 10 to stay in whole numbers. Lost pulses make a gap 2, 3, 4... times the normal one. A Genie
  // CM7600IC reversed at 4 times, and at 3 only some of the time
  static constexpr uint32_t REVERSAL_MULTIPLIER_X10 = 35;

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. at_end: the door is at OPEN or CLOSED; closing: it closes. gap_us: the longest gap
  // between two pulses, or since the last one
  bool check(uint32_t pulses, uint32_t elapsed_ms, uint32_t gap_us, bool awake, bool at_end, bool closing);

  // The opener reversed the door for the beam break
  void hold() { this->hold_left_ms_ = HOLD_MS; }
  bool held() const { return this->hold_left_ms_ != 0; }

  // The pin read clear. Not part of check(): it also ends a gap from while the sensor slept
  void break_over() {
    this->loss_ms_ = 0;
    this->counted_ = false;
  }
  // How long the beam was interrupted, going by the gap; 0: no gap was long enough
  uint16_t estimated_loss_ms() const { return this->loss_ms_; }
  // The last check was a beam break, but no gap was long enough for the reversal
  bool undecided() const { return (this->low_history_ & 1) != 0 && this->loss_ms_ == 0; }
  // Counts the break as the opener's reversal: true once for each break, when a gap was long enough
  bool count_reversal() {
    if (this->loss_ms_ == 0 || this->counted_) {
      return false;
    }
    this->counted_ = true;
    return true;
  }

 private:
  // Rates, their sums and MARGIN are in 1/256 pulse per check period
  static constexpr uint32_t PULSE = 256;         // one pulse in that unit
  static constexpr uint32_t MARGIN = 3 * PULSE;  // below the learned rate
  // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
  static constexpr uint8_t SLOWER_CHECKS = 20;
  // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
  // below it two checks in three, while one walking through the beam is gone within 20 checks
  static constexpr uint8_t SLOWER_WINDOW = 30;

  // Whether gap_us is long enough for the reversal. Takes the length of the interruption from it
  bool check_gap_(uint32_t gap_us);
  // Whether a check while the door closes, or while a beam break holds (held), is below the learned
  // rate. Learns the rate of a sensor that has been below it for long: false then
  bool check_low_(uint32_t rate, bool held);
  void clear_low_run_() {
    this->low_history_ = 0;
    this->low_sum_ = 0;
    this->low_checks_ = 0;
  }
  // Starts a new block average from rate
  void set_rate_(uint32_t rate) {
    this->rate_ = rate;
    this->sum_ = 0;
    this->checks_ = 0;
  }

  // The small members last: DryContactDoor's follow them without padding
  uint32_t rate_{0};          // learned, 0 until then
  uint32_t sum_{0};           // of the block average
  uint32_t low_sum_{0};       // of the beam break checks since the latest run of them began
  uint32_t low_history_{0};   // the recent checks compared with the rate, newest in bit 0; set: a beam break
  uint16_t low_checks_{0};    // how many low_sum_ adds up
  uint16_t hold_left_ms_{0};  // how much longer the beam break holds; 0: none does
  uint16_t loss_ms_{0};       // since the last clear check, 0: no gap was long enough
  uint8_t checks_{0};         // of the block average
  bool counted_{false};       // count_reversal() was true for this break
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
