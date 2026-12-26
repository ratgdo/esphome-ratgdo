#include "obstruction_input.h"

namespace esphome::ratgdo {

void IRAM_ATTR HOT ObstructionInput::isr(ObstructionInput *arg) {
  arg->low_pulses_ = arg->low_pulses_ + 1;
#ifdef PROTOCOL_DRYCONTACT
  const uint32_t now_us = micros();
  const uint32_t gap_us = now_us - arg->last_pulse_us_;
  if (gap_us > arg->longest_gap_us_) {
    arg->longest_gap_us_ = gap_us;
  }
  arg->last_pulse_us_ = now_us;
#endif
}

}  // namespace esphome::ratgdo
