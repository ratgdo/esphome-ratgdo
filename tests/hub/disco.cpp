// The limit switches, a distance sensor that fails, whether the beeper plays, and a loop that comes late
#include "distance.h"
#include "firmware.h"

extern "C" {

bool beeping() { return player->is_playing(); }
void beep_on_arrival(bool enabled) { beeper->set_beep_on_arrival(enabled); }
void loop_blocked_for(uint32_t ms) { esphome::delay(ms); }
void vehicle_sensor_fails() { tof->status_set_warning(); }
void vehicle_door(bool open, bool closed) {
  open_limit->publish_state(open);
  close_limit->publish_state(closed);
}
void vehicle_door_open() { hub->door_open(); }
void vehicle_door_stop() { hub->door_stop(); }
void vehicle_obstruct(bool obstructed) {
  hub->received(obstructed ? esphome::ratgdo::ObstructionState::OBSTRUCTED : esphome::ratgdo::ObstructionState::CLEAR);
}
}
