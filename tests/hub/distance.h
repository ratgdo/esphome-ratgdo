#pragma once
// The readings of the distance sensor in DISTANCE_YAML
#include "firmware.h"

extern "C" {

void vehicle_distance(float meters) { tof->publish_state(meters); }
}
