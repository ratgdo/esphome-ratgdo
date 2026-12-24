// Commands to a Security+ 1.0 board
#include "firmware.h"

extern "C" {

void door_open() { hub->door_open(); }
void set_light(bool on) { hub->set_light(on); }
void set_lock(bool locked) { hub->set_lock(locked); }
}
