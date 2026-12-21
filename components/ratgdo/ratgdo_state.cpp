#include "ratgdo_state.h"

namespace esphome::ratgdo {

LightState light_state_toggle(LightState state)
{
    switch (state) {
    case LightState::OFF:
        return LightState::ON;
    case LightState::ON:
        return LightState::OFF;
        // 2 and 3 appears sometimes
    case LightState::UNKNOWN:
    default:
        return LightState::UNKNOWN;
    }
}

LockState lock_state_toggle(LockState state)
{
    switch (state) {
    case LockState::UNLOCKED:
        return LockState::LOCKED;
    case LockState::LOCKED:
        return LockState::UNLOCKED;
        // 2 and 3 appears sometimes
    case LockState::UNKNOWN:
    default:
        return LockState::UNKNOWN;
    }
}

LearnState learn_state_toggle(LearnState state)
{
    switch (state) {
    case LearnState::ACTIVE:
        return LearnState::INACTIVE;
    case LearnState::INACTIVE:
        return LearnState::ACTIVE;
        // 2 and 3 appears sometimes
    case LearnState::UNKNOWN:
    default:
        return LearnState::UNKNOWN;
    }
}

// In minutes; here, not in the header, so the firmware has one copy
static const uint8_t TTC_LIMIT_OPTION_MINUTES[] PROGMEM = RATGDO_TTC_LIMIT_MINUTES;
static_assert(sizeof(TTC_LIMIT_OPTION_MINUTES) == TTC_LIMIT_OPTION_COUNT);

uint16_t ttc_limit_option_seconds(size_t index)
{
    return static_cast<uint16_t>(progmem_read_byte(&TTC_LIMIT_OPTION_MINUTES[index]) * 60);
}

size_t ttc_limit_option_index(uint16_t seconds)
{
    for (size_t i = 0; i < TTC_LIMIT_OPTION_COUNT; i++) {
        if (ttc_limit_option_seconds(i) == seconds) {
            return i;
        }
    }
    return TTC_LIMIT_OPTION_OTHER;
}

size_t ttc_limit_option_shown(TtcState state, uint16_t seconds)
{
    if (ttc_is_disabled(state)) {
        return 0;
    }
    if (state == TtcState::TTC_UNKNOWN || seconds == TTC_SECONDS_UNKNOWN) {
        return TTC_LIMIT_OPTION_NONE;
    }
    return ttc_limit_option_index(seconds);
}

size_t ttc_limit_option_to_publish(TtcState state, uint16_t seconds, optional<size_t> shown, bool always)
{
    const size_t index = ttc_limit_option_shown(state, seconds);
    if (index == TTC_LIMIT_OPTION_NONE || always || !shown.has_value() || *shown != index) {
        return index;
    }
    return TTC_LIMIT_OPTION_NONE;
}

} // namespace esphome::ratgdo
