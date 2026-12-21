#pragma once

// Security+ 2.0: the auto close time select's options, generated from TTC_LIMIT_MINUTES in
// __init__.py; the only limits ratgdo sends

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/optional.h"
#include "ratgdo_state.h"
#include <cstddef>
#include <cstdint>

namespace esphome::ratgdo {

static constexpr uint8_t TTC_LIMIT_OPTION_COUNT = RATGDO_TTC_LIMIT_OPTION_COUNT; // Off first
// "Other", last: a limit set elsewhere that is none of the times; picking it sends nothing
static constexpr uint8_t TTC_LIMIT_OPTION_OTHER = TTC_LIMIT_OPTION_COUNT;
static constexpr uint8_t TTC_LIMIT_OPTION_NONE = TTC_LIMIT_OPTION_OTHER + 1;
// An option's seconds, index below TTC_LIMIT_OPTION_COUNT
uint16_t ttc_limit_option_seconds(size_t index);
// The option that is exactly these seconds, TTC_LIMIT_OPTION_OTHER for none
size_t ttc_limit_option_index(uint16_t seconds);

// Off while disabled (the opener can keep a limit then), NONE until state and limit are known
inline size_t ttc_limit_option_shown(TtcState state, uint16_t seconds)
{
    if (ttc_is_disabled(state)) {
        return 0;
    }
    if (state == TtcState::TTC_UNKNOWN || seconds == TTC_SECONDS_UNKNOWN) {
        return TTC_LIMIT_OPTION_NONE;
    }
    return ttc_limit_option_index(seconds);
}

// The option to publish, TTC_LIMIT_OPTION_NONE for none: a limit report republishes an unchanged
// option (always), so a refused set goes back
inline size_t ttc_limit_option_to_publish(TtcState state, uint16_t seconds, optional<size_t> shown, bool always)
{
    const size_t index = ttc_limit_option_shown(state, seconds);
    if (index == TTC_LIMIT_OPTION_NONE || always || !shown.has_value() || *shown != index) {
        return index;
    }
    return TTC_LIMIT_OPTION_NONE;
}

} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV2
