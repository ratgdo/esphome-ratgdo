#pragma once

#include "esphome/components/sensor/sensor.h"
#include <cstdint>

namespace esphome::ratgdo {

// The TTC limit in seconds; TTC_SECONDS_UNKNOWN shows as unknown (NAN)
void publish_ttc_seconds(sensor::Sensor* sensor, uint16_t seconds);

} // namespace esphome::ratgdo
