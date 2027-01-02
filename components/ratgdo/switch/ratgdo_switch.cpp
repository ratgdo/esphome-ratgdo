#include "ratgdo_switch.h"

namespace esphome::ratgdo {

void RATGDOSwitch::setup() {
  this->pin_->setup();
  this->restore(false);  // the pin of an ESP32 can still be on from before a restart
}

void RATGDOSwitch::write_state(bool state) {
  this->pin_->digital_write(state);
  this->publish_state(state);
}

#ifdef RATGDO_USE_VEHICLE_SENSORS
void RATGDOSwitch::on_vehicle_arriving(VehicleArrivingState state) {
  const bool arriving = state == VehicleArrivingState::YES;
  if (arriving) {
    this->lit_by_arrival_ = this->on_arrival_;
  }
  if (this->lit_by_arrival_) {
    this->write_state(arriving);
  }
}
#endif

}  // namespace esphome::ratgdo
