// The hub's values the test's YAML has no entity for
#include "firmware.h"

extern "C" {

int ttc_countdown() { return *hub->ttc_countdown; }
int log_level() { return esphome::ratgdo::log_level; }
}
