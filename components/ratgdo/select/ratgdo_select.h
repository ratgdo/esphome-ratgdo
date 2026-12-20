#pragma once

#include "../ratgdo.h"
#include "esphome/components/select/select.h"

namespace esphome::ratgdo {

// Shows ttc_limit_option_shown() for the hub's TTC state and limit: Off while TTC is disabled,
// otherwise the option nearest the opener's limit; nothing while unknown. Only publishes: it never
// sends a limit. A limit report publishes even an unchanged option (a refused or failed set puts
// the select back that way); a state report only a changed one
void publish_ttc_limit_option(select::Select* select, RATGDOComponent* hub, bool always);

} // namespace esphome::ratgdo
