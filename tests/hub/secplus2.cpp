// The hub's values the test's YAML has no entity for, and the client ID number
#include "firmware.h"

extern "C" {

int learn_state() { return static_cast<int>(*hub->learn_state); }
int battery_state() { return static_cast<int>(*hub->battery_state); }
int ttc_state() { return static_cast<int>(*hub->ttc_state); }
int ttc_countdown() { return *hub->ttc_countdown; }
void set_client_id(float value) { client_id->make_call().set_value(value).perform(); }
}
