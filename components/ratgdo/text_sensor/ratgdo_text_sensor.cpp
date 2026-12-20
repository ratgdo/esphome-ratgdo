#include "ratgdo_text_sensor.h"

namespace esphome::ratgdo {

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state)
{
    sensor->publish_state(TtcStateLabels::get_progmem_str(state, TtcState::TTC_UNKNOWN));
}

#ifdef USE_TIME
void RATGDOCloseAtTextSensor::countdown(uint16_t seconds)
{
    const ESPTime now = this->clock_->utcnow();
    char text[TtcCloseAt::TEXT_SIZE];
    const int len = this->close_at_.update(seconds, now.is_valid() ? static_cast<uint32_t>(now.timestamp) : 0, text);
    if (len >= 0) {
        this->publish_state(text, static_cast<size_t>(len));
    }
}
#endif

} // namespace esphome::ratgdo
