#include "obstruction_input.h"

namespace esphome::ratgdo {

void IRAM_ATTR HOT ObstructionInput::isr(ObstructionInput *arg) { arg->low_pulses_ = arg->low_pulses_ + 1; }

}  // namespace esphome::ratgdo
