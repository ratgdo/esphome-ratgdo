// Drives the vehicle sensors: the distance sensor and the limit switches in, the binary sensors out
#include "firmware.h"

extern "C" {

void vehicle_target(float mm) { target->make_call().set_value(mm).perform(); }
void vehicle_distance(float meters) { tof->publish_state(meters); }
void vehicle_door(bool open, bool closed) {
  open_limit->publish_state(open);
  close_limit->publish_state(closed);
}
#ifdef WITH_DETECTED
bool vehicle_detected() { return detected->state; }
#endif
bool vehicle_arriving() { return arriving->state; }
bool vehicle_leaving() { return leaving->state; }
}
