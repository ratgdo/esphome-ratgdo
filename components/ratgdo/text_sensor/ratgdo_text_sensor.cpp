#include "ratgdo_text_sensor.h"
#include "esphome/core/progmem.h"

namespace esphome::ratgdo {

// User-facing labels, indexed by the TtcState value; TtcState_to_string() stays enum-shaped for the
// logs. The values the opener never sends are empty.
PROGMEM_STRING_TABLE(TtcStateLabels, "Unknown", "", "Counting", "", "", "", "", "", "", "Disabled", "Holding",
    "Closing alert", "Ready", "Init (enabled)", "Init (disabled)");
static_assert(TtcStateLabels::COUNT == static_cast<uint8_t>(TtcState::TTC_INITIALIZING_DISABLED) + 1,
    "one label for each TtcState value up to the last");

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state)
{
    sensor->publish_state(TtcStateLabels::get_progmem_str(state, TtcState::TTC_UNKNOWN));
}

} // namespace esphome::ratgdo
