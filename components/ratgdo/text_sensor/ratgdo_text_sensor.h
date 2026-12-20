#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/defines.h"
#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

namespace esphome::ratgdo {

void publish_ttc_state(text_sensor::TextSensor* sensor, TtcState state);

#ifdef USE_TIME
// "Auto close at": when the opener will close (TtcCloseAt), from its countdown and the clock
class RATGDOCloseAtTextSensor : public text_sensor::TextSensor {
public:
    void set_time(time::RealTimeClock* clock) { this->clock_ = clock; }
    // Each countdown the hub publishes (TTC_SECONDS_UNKNOWN once counting ends)
    void countdown(uint16_t seconds);

protected:
    time::RealTimeClock* clock_ { nullptr };
    TtcCloseAt close_at_;
};
#endif

} // namespace esphome::ratgdo
