#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/text_sensor/text_sensor.h"

namespace esphome::ratgdo {

// "Auto close at": when the opener will close (close_at), from its countdown and the system clock
void publish_ttc_close_at(text_sensor::TextSensor* sensor, TtcCloseAt* close_at, uint16_t countdown);

} // namespace esphome::ratgdo
