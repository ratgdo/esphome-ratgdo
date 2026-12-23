#include "ratgdo_text_sensor.h"
#include "ttc_close_at.h"

namespace esphome::ratgdo {

// The close time shown, 0 for none; one "Auto close at" sensor per build
static uint32_t close_at_epoch = 0; // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

void publish_ttc_close_at(text_sensor::TextSensor* sensor, uint16_t countdown)
{
    char text[TTC_CLOSE_AT_TEXT_SIZE];
    // What a time component's timestamp_now() reads
    if (ttc_close_at_update(close_at_epoch, countdown, ::time(nullptr), text)) {
        sensor->publish_state(text);
    }
}

} // namespace esphome::ratgdo
