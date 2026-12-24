#include "firmware.h"

extern "C" {

int cover_operation() { return static_cast<int>(cover_door->current_operation); }
}
