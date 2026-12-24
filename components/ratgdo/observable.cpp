#include "observable.h"
#include "common.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.observable");

void log_multiple_subscribers() {
  ESP_LOGE(TAG, "SingleObservable already has a subscriber! This will overwrite the existing subscriber.");
}

void log_observer_overflow() { ESP_LOGE(TAG, "observable has too many subscribers! Ignoring new subscriber."); }

void publish_deferred(const void *observable, void (*publish)(const void *)) {
  // Replaces a call still pending for the same observable
  App.scheduler.set_timeout(observable, 0, [observable, publish] { publish(observable); });
}

}  // namespace esphome::ratgdo
