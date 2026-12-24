// A Security+ 2.0 board with every entity the opener's packets feed
#include "firmware.h"

extern "C" {

int door_state() { return static_cast<int>(*hub->door_state); }
int light_state() { return static_cast<int>(*hub->light_state); }
int lock_state() { return static_cast<int>(*hub->lock_state); }
int learn_state() { return static_cast<int>(*hub->learn_state); }
int battery_state() { return static_cast<int>(*hub->battery_state); }
void set_client_id(float value) { client_id->make_call().set_value(value).perform(); }
}
