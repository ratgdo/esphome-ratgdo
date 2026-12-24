#pragma once

#include "esphome/core/defines.h"
#include "observable.h"
#include "ratgdo_state.h"

#include <bitset>
#include <cstdint>

namespace esphome::ratgdo {

// The vehicle sensors, a base of RATGDOComponent: whether a car is in view of the distance sensor, and whether it
// arrives or leaves. Nothing on a board without a vehicle sensor
#ifdef RATGDO_USE_VEHICLE_SENSORS

#ifndef RATGDO_VEHICLE_DETECTED_OBSERVED
#error "RATGDO_VEHICLE_DETECTED_OBSERVED must be defined by codegen"
#endif
#ifndef RATGDO_VEHICLE_ARRIVING_OBSERVED
#error "RATGDO_VEHICLE_ARRIVING_OBSERVED must be defined by codegen"
#endif
#ifndef RATGDO_VEHICLE_LEAVING_OBSERVED
#error "RATGDO_VEHICLE_LEAVING_OBSERVED must be defined by codegen"
#endif

class RATGDOComponent;

class HubVehicle {
 public:
  SingleObservable<VehicleDetectedState, RATGDO_VEHICLE_DETECTED_OBSERVED> vehicle_detected_state{
      VehicleDetectedState::NO};
  SingleObservable<VehicleArrivingState, RATGDO_VEHICLE_ARRIVING_OBSERVED> vehicle_arriving_state{
      VehicleArrivingState::NO};
  SingleObservable<VehicleLeavingState, RATGDO_VEHICLE_LEAVING_OBSERVED> vehicle_leaving_state{VehicleLeavingState::NO};

  void set_vehicle_detected_publisher(void (*fn)(VehicleDetectedState)) { this->vehicle_detected_state.subscribe(fn); }
  void set_vehicle_arriving_publisher(void (*fn)(VehicleArrivingState)) { this->vehicle_arriving_state.subscribe(fn); }
  void set_vehicle_leaving_publisher(void (*fn)(VehicleLeavingState)) { this->vehicle_leaving_state.subscribe(fn); }

 protected:
  // From the hub's setup(): watches the door
  void vehicle_setup_();
  // Each reading of the distance sensor
  void vehicle_distance_(int16_t distance);

 private:
  RATGDOComponent *hub_();
  void door_changed_(DoorState state);
  // For ms from now a car that comes into view arrives, and one that goes out of view leaves
  void set_window_end_(uint32_t ms);
  // Call once per change of vehicle_detected_state
  void presence_change_(bool detected);

  // The last readings: whether each was within the target distance. The length decides how many out of range
  // readings it takes until the car is gone
  std::bitset<256> in_range_;
  int last_presence_percent_{-1};
  int presence_off_counter_{0};
  DoorState last_door_state_{DoorState::UNKNOWN};
  bool window_active_{false};
};

#else

class HubVehicle {
 protected:
  void vehicle_setup_() {}
  void vehicle_distance_(int16_t) {}
};

#endif

}  // namespace esphome::ratgdo
