#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// Beam breaks on the obstruction pin, for an opener that reports nothing: whether a check of
// ObstructionInput::loop() is one, and whether the opener reversed the door for it.
//
// The break: a gap long enough for the opener's reversal (REVERSAL_MULTIPLIER_X10). It shows while the door
// closes, and one taken as the reversal goes on until a check reads clear, whatever the door does meanwhile. A
// check without pulses, or before the sensor has settled awake, is left to the check for asleep or obstructed.
//
// The normal gap: that of the average rate of AVERAGE_CHECKS clear checks in a row. Nothing is learned while
// the sensor sleeps or shows an obstruction. A check with a long gap teaches only when its pulses are evenly
// spaced: that is a slower sensor, not an interrupted beam.
class BeamBreaks {
 public:
  static constexpr uint8_t AVERAGE_CHECKS = 40;  // about 2 s
  // The gap that counts as the opener's reversal, in tenths of the sensor's normal one: a Genie CM7600IC
  // reversed at 4 times (3 lost pulses), and at 3 only some of the time. On ESP32 a flash erase holds the
  // interrupt back for 25 to 58 ms, which reads as a break
  static constexpr uint32_t REVERSAL_MULTIPLIER_X10 = 35;

  // One check that counted pulses over elapsed_ms, awake when the sensor has settled: whether it is a
  // beam break. gap_us as in ObstructionInput; closing: the door closes; obstructed: the sensor shows an
  // obstruction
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
  void set_reversed() { this->handled_ = Handled::REVERSAL; }
  // While the break that is taken as the opener's reversal lasts, until a limit switch shows where the door is
  bool reversal_inferred() const { return this->handled_ == Handled::REVERSAL; }
  // The door is at an end: what it did for the break is known, though the break may go on
  void end_reached() {
    if (this->handled_ == Handled::REVERSAL) {
      this->handled_ = Handled::REVERSAL_OVER;
    }
  }
  // The pin read clear. Not part of check(): it also ends a gap from while the sensor slept
  void break_over() {
    this->loss_ms_ = 0;
    this->handled_ = Handled::NO;
  }
  // How long the beam was interrupted, going by the gap; 0: no gap was long enough
  uint16_t estimated_loss_ms() const { return this->loss_ms_; }

 private:
  enum class Handled : uint8_t { NO, NO_REVERSAL, REVERSAL, REVERSAL_OVER };
  static constexpr uint32_t PULSE = 256;  // rates and their sum are in 1/256 pulse per check period

  // Whether gap_us is long enough for a break; sets loss_ms_ if so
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
  uint16_t loss_ms_{0};  // estimated_loss_ms(), since the last clear check
  uint8_t checks_{0};    // in the average
  Handled handled_{Handled::NO};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
