#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// Beam breaks on the obstruction pin, for an opener that reports nothing: read from the pulses counted in
// each check of obstruction_loop() against the rate learned for the sensor, and how long a break has
// lasted, which says whether the opener reversed the closing door for it. check() is defined in
// beam_breaks_impl.h, compiled once with DryContactDoor.
//
// While the door is closing, a check more than MARGIN below the learned pulse rate is a beam break:
// someone walking through it still leaves a few pulses, so the zero-pulse obstructed check misses it,
// while the opener reverses the door. The rate is a block average of the last AVERAGE_CHECKS clear
// checks, leaving out only the beam breaks, so whenever the door is not closing it follows the sensor,
// also after a drop in its pulse rate.
// A check with no pulses, or before the sensor has settled awake, is left to the zero-pulse
// asleep/obstructed check, so a sleeping sensor never reads as a beam break. The rate carries
// over a sleep, so a sensor that sleeps between moves is checked once it settles awake in a close;
// one that now pulses slower is learned while the door opens, or at rest if it stays awake. One
// that slows down just before a close reads as a beam break for SLOWER_CHECKS (about 1 s),
// then its rate is taken from those checks alone. A partial blockage held that long looks the same and
// is learned too, so its report clears after about 1 s, but never as a rate so low that no later
// check could read as a beam break: those runs keep reading as one.
// A beam break the opener reversed for (hold()) holds, its checks starting no run toward learning a
// slower sensor, whatever the door does meanwhile (the opener's pause, its reversal, a close it makes
// on its own), until a check reads clear, the door reaches OPEN or CLOSED, or HOLD_MS pass. A sensor
// that slowed down during the close is learned at rest at the end, or once that bound is up.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // checks per block average, about 2 s
  // The longest a beam break holds after hold()
  static constexpr uint16_t HOLD_MS = 30000;
  // How long the beam must be missing while the door closes to count as the opener reversing it: a
  // shorter loss (a glitch) only shows as an obstruction. Someone walking through breaks it longer
  static constexpr uint8_t REVERSAL_MS = 75;

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. at_end: the door is at OPEN or CLOSED; closing: it closes
  bool check(uint32_t pulses, uint32_t elapsed_ms, bool awake, bool at_end, bool closing);

  // The opener reversed the door for the beam break
  void hold() { this->hold_left_ms_ = HOLD_MS; }
  bool held() const { return this->hold_left_ms_ != 0; }

  // The pin read clear: the break is over
  void clear() { this->blocked_ms_ = 0; }
  // Blocked, but not yet for REVERSAL_MS: the next check or two reads it clear or counts it
  bool undecided() const { return this->blocked_ms_ != 0 && this->blocked_ms_ < REVERSAL_MS; }
  // The pin read blocked: whether that has now lasted REVERSAL_MS, once for each break
  bool reversal_due() {
    if (this->blocked_ms_ < REVERSAL_MS || this->blocked_ms_ == COUNTED) {
      return false;
    }
    this->blocked_ms_ = COUNTED;
    return true;
  }

 private:
  static constexpr float MARGIN = 3;  // pulses per check below the learned rate
  // Beam break checks, about 1 s of them, after which the sensor is taken to pulse slower
  static constexpr uint8_t SLOWER_CHECKS = 20;
  // ...out of this many recent checks: a sensor whose rate sits on the threshold still counts
  // below it two checks in three, while one walking through the beam is gone within 20 checks
  static constexpr uint8_t SLOWER_WINDOW = 30;
  static constexpr uint8_t COUNTED = 255;  // blocked_ms_: REVERSAL_MS was reached

  // Counts how long the beam was missing in a check
  void count_blocked_(uint32_t pulses, uint32_t elapsed_ms);
  // Whether a check while the door closes, or while a beam break holds (held), is below the learned
  // rate. Learns the rate of a sensor that has been below it for long: false then
  bool low_(float pulses_per_check, bool held);
  void clear_low_run_() {
    this->low_history_ = 0;
    this->low_sum_ = 0;
    this->low_checks_ = 0;
  }
  // Starts a new block average from rate
  void set_rate_(float rate) {
    this->rate_ = rate;
    this->sum_ = 0;
    this->checks_ = 0;
  }

  // The small members last: DryContactDoor's follow them without padding
  float rate_{0};            // learned pulses per check period, 0 until learned
  float sum_{0};             // of the block average
  float low_sum_{0};         // of the beam break checks since the latest run of them began
  uint32_t low_history_{0};  // one bit per recent closing check, set for a beam break
  uint16_t low_checks_{0};
  uint16_t hold_left_ms_{0};  // how much longer the beam break holds; 0: none does
  uint8_t checks_{0};         // of the block average
  // How long the beam has been missing since the last clear check, going by the pulses missed
  uint8_t blocked_ms_{0};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
