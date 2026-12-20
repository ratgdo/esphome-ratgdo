#include "ratgdo_text_sensor.h"

namespace esphome::ratgdo {

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state)
{
    sensor->publish_state(TtcStateLabels::get_progmem_str(state, TtcState::TTC_UNKNOWN));
}

} // namespace esphome::ratgdo
