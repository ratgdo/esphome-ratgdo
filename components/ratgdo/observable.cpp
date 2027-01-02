#include "observable.h"
#include "common.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.observable");

void log_no_room() { ESP_LOGE(TAG, "SingleObservable has no room for a subscriber! Ignoring it."); }

// A bit for each observed value
static uint32_t changed = 0;  // NOLINT(cppcoreguidelines-avoid-non-const-global-variables)

void publish_later(uint8_t place) { changed |= 1UL << place; }

uint32_t take_changed(uint8_t place) {
  const uint32_t bit = changed & (1UL << place);
  changed ^= bit;
  return bit;
}

}  // namespace esphome::ratgdo
