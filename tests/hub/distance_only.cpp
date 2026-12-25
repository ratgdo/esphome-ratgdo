#include "firmware.h"

extern "C" {

void vehicle_distance(float meters) { tof->publish_state(meters); }
}
