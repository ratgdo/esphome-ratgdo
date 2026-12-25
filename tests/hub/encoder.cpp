#include "firmware.h"

extern "C" {

int cover_operation() { return static_cast<int>(cover_door->current_operation); }
void cover_stop() { cover_door->make_call().set_command_stop().perform(); }
void cover_toggle() { cover_door->make_call().set_command_toggle().perform(); }
}
