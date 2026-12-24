// Commands to a Security+ 1.0 board
#include "firmware.h"

extern "C" {

void door_open() { hub->door_open(); }
void light_on() { hub->light_on(); }
void lock() { hub->lock(); }
}
