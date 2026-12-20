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

// Two digits of v at p
static void put_2_digits(char* p, uint32_t v)
{
    p[0] = static_cast<char>('0' + v / 10);
    p[1] = static_cast<char>('0' + v % 10);
}

int TtcCloseAt::update(uint16_t countdown, uint32_t now, char (&text)[TEXT_SIZE])
{
    if (countdown == TTC_SECONDS_UNKNOWN) {
        if (this->epoch_ == 0) {
            return -1;
        }
        this->epoch_ = 0;
        text[0] = '\0';
        return 0;
    }
    if (now < MIN_VALID_EPOCH) {
        return -1; // no time to give yet
    }
    const uint32_t epoch = now + (countdown * COUNT_S_NUM + COUNT_S_DEN / 2) / COUNT_S_DEN;
    const uint32_t moved = epoch > this->epoch_ ? epoch - this->epoch_ : this->epoch_ - epoch;
    if (this->epoch_ != 0 && moved <= RESYNC_S) {
        return -1;
    }
    this->epoch_ = epoch;
    // The civil date of the day count (Howard Hinnant's civil_from_days), without libc's time
    // functions or a format string, which would sit in RAM on ESP8266
    const uint32_t secs = epoch % 86400;
    const uint32_t z = epoch / 86400 + 719468;
    const uint32_t era = z / 146097;
    const uint32_t doe = z - era * 146097;
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153;
    const uint32_t day = doy - (153 * mp + 2) / 5 + 1;
    const uint32_t month = mp < 10 ? mp + 3 : mp - 9;
    const uint32_t year = yoe + era * 400 + (month <= 2 ? 1 : 0);
    put_2_digits(text, year / 100);
    put_2_digits(text + 2, year % 100);
    text[4] = '-';
    put_2_digits(text + 5, month);
    text[7] = '-';
    put_2_digits(text + 8, day);
    text[10] = 'T';
    put_2_digits(text + 11, secs / 3600);
    text[13] = ':';
    put_2_digits(text + 14, secs / 60 % 60);
    text[16] = ':';
    put_2_digits(text + 17, secs % 60);
    text[19] = '+';
    put_2_digits(text + 20, 0);
    text[22] = ':';
    put_2_digits(text + 23, 0);
    text[25] = '\0';
    return TEXT_SIZE - 1;
}

} // namespace esphome::ratgdo
