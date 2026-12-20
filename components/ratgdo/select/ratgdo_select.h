#pragma once

#include "esphome/components/select/select.h"
#include <cstdint>

namespace esphome::ratgdo {

// Shows the option nearest the opener's auto close limit (Off for 0); nothing while it is unknown.
// Only publishes: it never sends a limit
void publish_ttc_limit_option(select::Select* select, uint16_t seconds);

} // namespace esphome::ratgdo
