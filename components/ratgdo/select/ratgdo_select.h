#pragma once

#include "../ratgdo.h"
#include "../ttc_limit_options.h"
#include "esphome/components/select/select.h"

namespace esphome::ratgdo {

#ifdef PROTOCOL_SECPLUSV2
// Publishes ttc_limit_option_shown(); always republishes when always is set, else only a change
void publish_ttc_limit_option(select::Select* select, RATGDOComponent* hub, bool always);
#endif

} // namespace esphome::ratgdo
