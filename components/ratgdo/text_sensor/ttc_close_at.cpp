#include "ttc_close_at.h"
#include "../ratgdo_state.h"
#include "esphome/core/helpers.h"
#include "esphome/core/time.h"

namespace esphome::ratgdo {

bool ttc_close_at_update(uint32_t& shown_epoch, uint16_t countdown, time_t now, char (&text)[TTC_CLOSE_AT_TEXT_SIZE])
{
    if (countdown == TTC_SECONDS_UNKNOWN) {
        if (shown_epoch == 0) {
            return false;
        }
        shown_epoch = 0;
        text[0] = '\0';
        return true;
    }
    if (now < internal::MIN_VALID_EPOCH) {
        return false; // no time to give yet
    }
    const uint32_t epoch = static_cast<uint32_t>(now) + (countdown * TTC_COUNT_S_NUM + TTC_COUNT_S_DEN / 2) / TTC_COUNT_S_DEN;
    const uint32_t moved = epoch > shown_epoch ? epoch - shown_epoch : shown_epoch - epoch;
    if (shown_epoch != 0 && moved <= TTC_CLOSE_AT_RESYNC_S) {
        return false;
    }
    shown_epoch = epoch;
    const ESPTime t = ESPTime::from_epoch_utc(epoch);
    buf_append_printf(text, sizeof(text), 0, "%04u-%02u-%02uT%02u:%02u:%02uZ", static_cast<unsigned>(t.year),
        static_cast<unsigned>(t.month), static_cast<unsigned>(t.day_of_month), static_cast<unsigned>(t.hour),
        static_cast<unsigned>(t.minute), static_cast<unsigned>(t.second));
    return true;
}

} // namespace esphome::ratgdo
