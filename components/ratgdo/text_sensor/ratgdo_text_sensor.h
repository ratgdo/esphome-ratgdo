#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <array>

namespace esphome::ratgdo {

// "Auto close at", from the countdown and the system clock
void publish_ttc_close_at(text_sensor::TextSensor* sensor, uint16_t countdown);

// The TTC state as the one byte text_sensor::publish_table_on_change() reads
inline std::array<uint8_t, 1> ttc_state_bytes(TtcState state) { return { static_cast<uint8_t>(state) }; }

// Unknown at boot; the first report still publishes, the change tracker starts unset
inline void publish_ttc_state_unknown(text_sensor::TextSensor* sensor) { sensor->publish_state(TtcStateLabels::get_progmem_str(0)); }

} // namespace esphome::ratgdo
