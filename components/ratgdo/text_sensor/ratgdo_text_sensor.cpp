#include "ratgdo_text_sensor.h"
#include "esphome/core/progmem.h"

namespace esphome::ratgdo {

// User-facing labels for TtcState; TtcState_to_string() stays enum-shaped for the logs
static ESPHOME_PGM_P ttc_state_display_name(TtcState state)
{
    switch (state) {
    case TtcState::TTC_ENABLED_READY:
        return ESPHOME_PSTR("Ready");
    case TtcState::TTC_ENABLED_COUNTING:
        return ESPHOME_PSTR("Counting");
    case TtcState::TTC_ENABLED_HOLDING:
        return ESPHOME_PSTR("Holding");
    case TtcState::TTC_DISABLED:
        return ESPHOME_PSTR("Disabled");
    case TtcState::TTC_INITIALIZING_ENABLED:
        return ESPHOME_PSTR("Init (enabled)");
    case TtcState::TTC_INITIALIZING_DISABLED:
        return ESPHOME_PSTR("Init (disabled)");
    case TtcState::TTC_CLOSING_ALERT:
        return ESPHOME_PSTR("Closing alert");
    default:
        return ESPHOME_PSTR("Unknown");
    }
}

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state)
{
    // The labels are in flash on ESP8266; copy to the stack before publishing
    char buf[sizeof("Init (disabled)")]; // the longest label
    ESPHOME_strncpy_P(buf, ttc_state_display_name(state), sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    sensor->publish_state(buf);
}

} // namespace esphome::ratgdo
