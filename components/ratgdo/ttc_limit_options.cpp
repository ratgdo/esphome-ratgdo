#include "ttc_limit_options.h"

#ifdef PROTOCOL_SECPLUSV2

#include "esphome/core/progmem.h"

namespace esphome::ratgdo {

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

} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV2
