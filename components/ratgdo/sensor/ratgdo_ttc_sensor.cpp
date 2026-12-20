#include "ratgdo_ttc_sensor.h"
#include "../ratgdo_state.h"

#include <cmath>

namespace esphome::ratgdo {

void publish_ttc_seconds(sensor::Sensor* sensor, uint16_t seconds)
{
    sensor->publish_state(seconds == TTC_SECONDS_UNKNOWN ? NAN : static_cast<float>(seconds));
}

} // namespace esphome::ratgdo
