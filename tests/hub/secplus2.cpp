// The hub's values the test's YAML has no entity for, and the action it does not call
#include "firmware.h"

extern "C" {

int ttc_countdown() { return *hub->ttc_countdown; }
void clear_paired_devices(const char *kind) { hub->clear_paired_devices(std::string(kind)); }
int log_level() { return esphome::ratgdo::log_level; }
void set_openings(uint16_t count) { hub->openings = count; }
// An automation that changes the value it runs on, from 1 to 2
void change_openings_again() {
  openings->add_on_state_callback([](float count) {
    if (count == 1) {
      hub->openings = 2;
    }
  });
}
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
