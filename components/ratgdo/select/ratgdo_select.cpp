#include "ratgdo_select.h"

#ifdef PROTOCOL_SECPLUSV2
namespace esphome::ratgdo {

void publish_ttc_limit_option(select::Select* select, RATGDOComponent* hub, bool always)
{
    const size_t index = ttc_limit_option_to_publish(*hub->ttc_state, *hub->ttc_limit, select->active_index(), always);
    if (index != TTC_LIMIT_OPTION_NONE) {
        select->publish_state(index);
    }
}

} // namespace esphome::ratgdo
#endif
