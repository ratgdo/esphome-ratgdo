// The hub's values the test's YAML has no entity for, and the action it does not call
#include "firmware.h"

// How often a sensor published since the first call
template<auto &Sensor> static int published() {
  static int count = -1;
  if (count < 0) {
    count = 0;
    Sensor->add_on_state_callback([](float) { count++; });
  }
  return count;
}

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
// Changes both, with an automation on the openings that changes the paired devices again
void change_openings_then_paired() {
  openings->add_on_state_callback([](float) { hub->paired_total = 9; });
  hub->openings = 1;
  hub->paired_total = 8;
}
int openings_published() { return published<openings>(); }
int paired_published() { return published<paired>(); }
}
