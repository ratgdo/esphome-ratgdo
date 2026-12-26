#include "firmware.h"

extern "C" void clear_sync_failed() { sync_failed->publish_state(false); }
