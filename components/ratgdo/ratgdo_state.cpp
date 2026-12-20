#include "ratgdo_state.h"
#include "esphome/core/hal.h"

#include <cstdlib>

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

// In minutes, in option order. Defined here, not in the header, so the firmware has one copy
static const uint8_t TTC_LIMIT_OPTION_MINUTES[TTC_LIMIT_OPTION_COUNT] PROGMEM = { 0, 1, 5, 10, 15, 20, 30, 60, 90 };

uint16_t ttc_limit_option_seconds(size_t index)
{
    return index < TTC_LIMIT_OPTION_COUNT ? static_cast<uint16_t>(progmem_read_byte(&TTC_LIMIT_OPTION_MINUTES[index]) * 60)
                                          : TTC_SECONDS_UNKNOWN;
}

bool ttc_limit_is_option(uint16_t seconds)
{
    for (size_t i = 0; i < TTC_LIMIT_OPTION_COUNT; i++) {
        if (ttc_limit_option_seconds(i) == seconds) {
            return true;
        }
    }
    return false;
}

size_t ttc_limit_option_shown(TtcState state, uint16_t seconds)
{
    if (ttc_is_disabled(state)) {
        return 0;
    }
    if (state == TtcState::TTC_UNKNOWN || seconds == TTC_SECONDS_UNKNOWN) {
        return TTC_LIMIT_OPTION_COUNT;
    }
    if (seconds == 0) {
        return 0;
    }
    // The nearest time; a later one only wins when strictly nearer, so a tie keeps the shorter
    size_t best = 1;
    int32_t best_d = std::abs(static_cast<int32_t>(ttc_limit_option_seconds(best)) - seconds);
    for (size_t i = 2; i < TTC_LIMIT_OPTION_COUNT; i++) {
        const int32_t d = std::abs(static_cast<int32_t>(ttc_limit_option_seconds(i)) - seconds);
        if (d < best_d) {
            best = i;
            best_d = d;
        }
    }
    return best;
}

} // namespace esphome::ratgdo
