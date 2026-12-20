#include "ratgdo_select.h"

namespace esphome::ratgdo {

void publish_ttc_limit_option(select::Select* select, RATGDOComponent* hub, bool always)
{
    const size_t index = ttc_limit_option_shown(*hub->ttc_state, *hub->ttc_limit);
    if (index >= TTC_LIMIT_OPTION_COUNT) {
        return;
    }
    const auto shown = select->active_index();
    if (always || !shown.has_value() || *shown != index) {
        select->publish_state(index);
    }
}

} // namespace esphome::ratgdo
