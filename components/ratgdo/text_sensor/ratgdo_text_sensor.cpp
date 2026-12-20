#include "ratgdo_text_sensor.h"
#include <cstring>

namespace esphome::ratgdo {

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state)
{
    sensor->publish_state(TtcStateLabels::get_progmem_str(state, TtcState::TTC_UNKNOWN));
}

void publish_ttc_close_at(text_sensor::TextSensor* sensor, TtcCloseAt* close_at, uint16_t countdown)
{
    char text[TtcCloseAt::TEXT_SIZE];
    // What a time component's timestamp_now() reads
    if (close_at->update(countdown, ::time(nullptr), text)) {
        sensor->publish_state(text, std::strlen(text));
    }
}

} // namespace esphome::ratgdo
