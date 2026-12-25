// The distance sensor and the limit switches, whether the beeper plays, and a loop that comes late
#include "firmware.h"

extern "C" {

bool beeping() { return player->is_playing(); }
void vehicle_distance(float meters) { tof->publish_state(meters); }
void loop_blocked_for(uint32_t ms) { esphome::delay(ms); }
void vehicle_sensor_fails() { tof->status_set_warning(); }
void vehicle_door(bool open, bool closed) {
  open_limit->publish_state(open);
  close_limit->publish_state(closed);
}
}
