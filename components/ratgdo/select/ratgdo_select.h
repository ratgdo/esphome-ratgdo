#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/select/select.h"
#include <cstdint>

namespace esphome::ratgdo {

// Shows ttc_limit_option_shown(): Off while TTC is Disabled, otherwise the option nearest the
// opener's limit; nothing while it is unknown. Only publishes: it never sends a limit
void publish_ttc_limit_option(select::Select* select, TtcState state, uint16_t seconds);

} // namespace esphome::ratgdo
