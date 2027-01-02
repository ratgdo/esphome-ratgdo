#include "observable.h"
#include "esphome/core/application.h"

namespace esphome::ratgdo {

void publish_deferred(const void *observable, void (*publish)(const void *)) {
  // Replaces a call still pending for the same observable
  App.scheduler.set_timeout(observable, 0, [observable, publish] { publish(observable); });
}

}  // namespace esphome::ratgdo
