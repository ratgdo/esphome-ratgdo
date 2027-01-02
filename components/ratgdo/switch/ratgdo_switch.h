#pragma once

#include "../ratgdo_state.h"
#include "esphome/components/switch/switch.h"
#include "esphome/core/defines.h"
#include "esphome/core/gpio.h"

namespace esphome::ratgdo {

// The LED, and the parking laser
class RATGDOSwitch final : public switch_::Switch {
 public:
  // Not "= default": placement new would zero-fill .bss that is already zero
  RATGDOSwitch() {}
  // From the hub's setup()
  void setup();

  void write_state(bool state) override;
  void set_pin(GPIOPin *pin) { this->pin_ = pin; }
#ifdef RATGDO_USE_VEHICLE_SENSORS
  // Its item in the hub's vehicle_arriving function
  void on_vehicle_arriving(VehicleArrivingState state);
#endif
  // From the board YAML's "Laser on arrival" switch: whether it goes on when a vehicle arrives, from the next one on.
  // Without a vehicle sensor it does nothing
  void set_on_arrival(bool on_arrival) { this->on_arrival_ = on_arrival; }

 protected:
  GPIOPin *pin_;
  bool on_arrival_{true};
  bool lit_by_arrival_{false};  // only then does the end of the arrival turn it off
};

}  // namespace esphome::ratgdo
