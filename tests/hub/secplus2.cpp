// The hub's values the test's YAML has no entity for
#include "firmware.h"

extern "C" {

int ttc_countdown() { return *hub->ttc_countdown; }
int log_level() { return esphome::ratgdo::log_level; }
// What only lambdas call
void light_toggle() { hub->light_toggle(); }
void lock_toggle() { hub->lock_toggle(); }
void set_openings(uint16_t count) { hub->openings = count; }
// How often the openings sensor published since the first call
int openings_published() {
  static int published = -1;
  if (published < 0) {
    published = 0;
    openings->add_on_state_callback([](float) { published++; });
  }
  return published;
}
}
