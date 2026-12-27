#include "hub_secplus2.h"

#include "common.h"
#include "paired_devices.h"

#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo");

bool HubSecplus2::received(const LearnState learn_state) {
  LOG_STATE("Learn", LearnState_to_string(learn_state));
  if (*this->learn_state == learn_state) {
    return false;
  }
  this->learn_state = learn_state;
  return true;
}

void HubSecplus2::received(const Openings openings) {
  if (openings.flag == 0 || *this->openings != 0) {
    this->openings = openings.count;
    ESP_LOGD(TAG, "Openings: %d", *this->openings);
  } else {
    ESP_LOGD(TAG, "Ignoring openings, not from our request");
  }
}

void HubSecplus2::received(const PairedDeviceCount pdc) {
  ESP_LOGD(TAG, "Paired device count, kind=%s count=%d", LOG_STR_ARG(PairedDevice_to_string(pdc.kind)), pdc.count);
  for_each_paired_count(*this, [&pdc](PairedDevice kind, auto &count) {
    if (kind == pdc.kind) {
      count = pdc.count;
    }
  });
}

// The TTC state sensor follows the opener's TTC_STATE broadcasts
void HubSecplus2::received(const TtcState state) {
  LOG_STATE("TTC", ttc_state_log_str(state));
  this->ttc_state = state;
}

void HubSecplus2::received(const TtcLimit limit) {
  ESP_LOGD(TAG, "TTC limit=%us", limit.seconds);
  this->ttc_limit = limit.seconds;
}

void HubSecplus2::received(const TtcCountdown countdown) {
  if (countdown.seconds != TTC_SECONDS_UNKNOWN) {
    ESP_LOGD(TAG, "TTC countdown=%us", countdown.seconds);
  }
  this->ttc_countdown = countdown.seconds;
}

void HubSecplus2::received(const BatteryState battery_state) {
  LOG_STATE("Battery", BatteryStateLabels::get_log_str(battery_state));
  this->battery_state = battery_state;
}

}  // namespace esphome::ratgdo
