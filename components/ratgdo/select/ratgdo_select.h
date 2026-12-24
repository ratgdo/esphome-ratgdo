#pragma once

#include "../ratgdo.h"
#include "../ttc_limit_options.h"
#include "esphome/components/select/select.h"

namespace esphome::ratgdo {

#ifdef PROTOCOL_SECPLUSV2
// Publishes what ttc_limit_option_to_publish() picks: with always set an unchanged option too
void publish_ttc_limit_option(select::Select *select, RATGDOComponent *hub, bool always);
#endif

}  // namespace esphome::ratgdo
