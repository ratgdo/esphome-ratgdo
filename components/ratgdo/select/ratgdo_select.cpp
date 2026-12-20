#include "ratgdo_select.h"
#include "../ratgdo_state.h"

namespace esphome::ratgdo {

void publish_ttc_limit_option(select::Select* select, uint16_t seconds)
{
    const size_t index = ttc_limit_option_nearest(seconds);
    if (index < TTC_LIMIT_OPTION_COUNT) {
        select->publish_state(index);
    }
}

} // namespace esphome::ratgdo
