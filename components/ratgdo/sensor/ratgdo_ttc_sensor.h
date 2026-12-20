#pragma once

#include "esphome/components/sensor/sensor.h"
#include <cstdint>

namespace esphome::ratgdo {

// A TTC limit or countdown in seconds; TTC_SECONDS_UNKNOWN shows as unknown (NAN)
void publish_ttc_seconds(sensor::Sensor* sensor, uint16_t seconds);

} // namespace esphome::ratgdo
