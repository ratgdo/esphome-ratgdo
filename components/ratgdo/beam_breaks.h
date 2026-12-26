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
// The length: the pulses missed say how long the beam has been blocked, also in the checks without
// pulses, a sleeping sensor's too until break_over(). A break counts as the opener's reversal once.
//
// The gap: an opener also reverses for a break too short for the pulse count to show, or split between two
// checks. While the door closes, a gap between two pulses longer than GAP_PERIODS_X2 allows is a beam
// break and counts as the reversal, whatever REVERSAL_MS is.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // checks per block average, about 2 s
  static constexpr uint16_t HOLD_MS = 30000;
  // How long the beam must be missing while the door closes to count as the opener reversing it: a
  // shorter loss (a glitch) only shows as an obstruction. Someone walking through breaks it longer
  static constexpr uint8_t REVERSAL_MS = 12;
  // The gap that shows a beam break, in half periods of the learned rate: two lost pulses in a row leave a
  // gap of 3 periods, three leave 4. A Genie CM7600IC reversed on three, and on two only some of the time
  static constexpr uint32_t GAP_PERIODS_X2 = 7;

  // The longest gap between two pulses in the check that follows
  void gap(uint32_t gap_us) { this->gap_us_ = gap_us; }

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. at_end: the door is at OPEN or CLOSED; closing: it closes
  bool check(uint32_t pulses, uint32_t elapsed_ms, bool awake, bool at_end, bool closing);

  // The opener reversed the door for the beam break
  void hold() { this->hold_left_ms_ = HOLD_MS; }
  bool held() const { return this->hold_left_ms_ != 0; }

  // The pin read clear. Not part of check(): it also ends the time counted while the sensor slept
  void break_over() {
    this->blocked_ms_ = 0;
    this->gap_break_ = false;
  }
  // Estimate before count_reversal() replaces it with the counted marker.
  uint8_t estimated_loss_ms() const { return this->blocked_ms_; }
  // Blocked, but not yet for REVERSAL_MS
  bool undecided() const { return this->blocked_ms_ != 0 && this->blocked_ms_ < REVERSAL_MS; }
  // Counts the break as the opener's reversal: true once for each break, when it has lasted REVERSAL_MS
  // or a gap showed it
  bool count_reversal() {
    if ((this->blocked_ms_ < REVERSAL_MS && !this->gap_break_) || this->blocked_ms_ == COUNTED) {
      return false;
    }
    this->blocked_ms_ = COUNTED;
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
  static constexpr uint8_t COUNTED = 255;  // blocked_ms_: REVERSAL_MS was reached

  // The beam was missing for ms of a check
  void blocked_for_(uint32_t ms) {
    if (this->blocked_ms_ != COUNTED) {
      this->blocked_ms_ = std::min<uint32_t>(this->blocked_ms_ + ms, COUNTED - 1);
    }
  }
  // How much of a check the beam was missing, by the pulses counted
  uint32_t blocked_ms_in_(uint32_t pulses, uint32_t elapsed_ms) const;
  // Whether a check while the door closes, or while a beam break holds (held), is below the learned
  // rate. Learns the rate of a sensor that has been below it for long: false then
  bool check_low_(uint32_t rate, bool held);
  // Whether gap_us shows a beam break, against the learned rate. Takes its length over
  bool check_gap_(uint32_t gap_us);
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
  uint32_t gap_us_{0};        // the longest gap between two pulses in the check that follows
  uint16_t low_checks_{0};    // how many low_sum_ adds up
  uint16_t hold_left_ms_{0};  // how much longer the beam break holds; 0: none does
  uint8_t checks_{0};         // of the block average
  // How long the beam has been missing since the last clear check, going by the pulses missed
  uint8_t blocked_ms_{0};
  bool gap_break_{false};  // a gap showed the break
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
