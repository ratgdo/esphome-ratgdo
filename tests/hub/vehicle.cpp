// What the vehicle sensors read, the distance sensor and the limit switches, and whether the beeper plays
#include "firmware.h"

extern "C" {

bool beeping() { return player->is_playing(); }
void vehicle_distance(float meters) { tof->publish_state(meters); }
void vehicle_door(bool open, bool closed) {
  open_limit->publish_state(open);
  close_limit->publish_state(closed);
}
}
