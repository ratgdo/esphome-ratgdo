#include "observable.h"
#include "common.h"
#include "esphome/core/log.h"

#include <utility>

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.observable");

void log_no_room() { ESP_LOGE(TAG, "SingleObservable has no room for a subscriber! Ignoring it."); }

// A bit for each observed value
static uint32_t changed = 0;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

void publish_later(uint8_t place) { changed |= 1UL << place; }

uint32_t take_changed() { return std::exchange(changed, 0); }

}  // namespace esphome::ratgdo
