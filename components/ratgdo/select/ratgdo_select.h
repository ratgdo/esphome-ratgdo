#pragma once

#include "../ratgdo.h"
#include "esphome/components/select/select.h"

namespace esphome::ratgdo {

// Publishes ttc_limit_option_shown(); always republishes when always is set, else only a change
void publish_ttc_limit_option(select::Select* select, RATGDOComponent* hub, bool always);

} // namespace esphome::ratgdo
