#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <array>

namespace esphome::ratgdo {

// "Auto close at", from the countdown and the system clock
void publish_ttc_close_at(text_sensor::TextSensor *sensor, uint16_t countdown);

// A state as the one byte text_sensor::publish_table_on_change() reads
template<typename State> inline std::array<uint8_t, 1> state_bytes(State state) {
  return {static_cast<uint8_t>(state)};
}

// Unknown at boot; the first report still publishes, the change tracker starts unset
template<typename Labels> inline void publish_state_unknown(text_sensor::TextSensor *sensor) {
  sensor->publish_state(Labels::get_progmem_str(0));
}

}  // namespace esphome::ratgdo
