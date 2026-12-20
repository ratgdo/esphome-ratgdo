#include "ratgdo_select.h"

namespace esphome::ratgdo {

void publish_ttc_limit_option(select::Select* select, TtcState state, uint16_t seconds)
{
    const size_t index = ttc_limit_option_shown(state, seconds);
    if (index < TTC_LIMIT_OPTION_COUNT) {
        select->publish_state(index);
    }
}

} // namespace esphome::ratgdo
