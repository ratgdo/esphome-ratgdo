// What the vehicle sensors read: the distance sensor and the limit switches
#include "firmware.h"

extern "C" {

void vehicle_distance(float meters) { tof->publish_state(meters); }
void vehicle_door(bool open, bool closed) {
  open_limit->publish_state(open);
  close_limit->publish_state(closed);
}
}
