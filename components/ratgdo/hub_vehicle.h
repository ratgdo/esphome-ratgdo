#pragma once

#include "esphome/core/defines.h"
#include "observable.h"
#include "ratgdo_state.h"

#include <bitset>
#include <cstdint>

namespace esphome::ratgdo {

// The vehicle sensors, a base of RATGDOComponent: whether a car is within the target distance of the
// distance sensor, and whether it arrives or leaves. Empty without a vehicle sensor configured
#ifdef RATGDO_USE_VEHICLE_SENSORS

class RATGDOComponent;

class HubVehicle {
 public:
  SingleObservable<VehicleDetectedState, RATGDO_VEHICLE_DETECTED_STATE_OBSERVED> vehicle_detected_state{
      VehicleDetectedState::NO};
  SingleObservable<VehicleArrivingState, RATGDO_VEHICLE_ARRIVING_STATE_OBSERVED> vehicle_arriving_state{
      VehicleArrivingState::NO};
  SingleObservable<VehicleLeavingState, RATGDO_VEHICLE_LEAVING_STATE_OBSERVED> vehicle_leaving_state{
      VehicleLeavingState::NO};

  void set_vehicle_detected_state_publisher(void (*fn)(VehicleDetectedState)) {
    this->vehicle_detected_state.subscribe(fn);
  }
  void set_vehicle_arriving_state_publisher(void (*fn)(VehicleArrivingState)) {
    this->vehicle_arriving_state.subscribe(fn);
  }
  void set_vehicle_leaving_state_publisher(void (*fn)(VehicleLeavingState)) {
    this->vehicle_leaving_state.subscribe(fn);
  }

  // From the number
  void set_target_distance_measurement(int16_t distance) { this->target_distance_ = distance; }

  // From the door_state and obstruction_state publishers
  void door_changed(DoorState state);
  void obstruction_changed(ObstructionState state);

 protected:
  // Each reading of the distance sensor
  void vehicle_distance_(int16_t distance);

 private:
  RATGDOComponent *hub_();
  // Ends the window, in which a car arrives or leaves, ms from now
  void set_window_end_(uint32_t ms);
  // As the door starts to open: picks off_samples_ by how steady the last 256 readings of the parked car were
  void measure_presence_noise_();
  // How many out of range readings it takes now until the car is gone
  int required_off_samples_() const;
  // Sets vehicle_detected_state; call only when it changes
  void presence_change_(VehicleDetectedState state);

  // The last readings: whether each was within the target distance
  std::bitset<256> in_range_;
  uint16_t sample_count_{0};
  int16_t out_of_range_counter_{0};
  // Set for a car that was there before the door opened, otherwise 0
  int16_t off_samples_{0};
  int16_t target_distance_{-1};
  int8_t last_presence_percent_{-1};
  DoorState last_door_state_{DoorState::UNKNOWN};
  bool window_active_{false};
  bool obstruction_recent_{false};
  bool off_hold_{false};
};

#else

class HubVehicle {
 public:
  // The target distance number may be configured without a vehicle sensor
  void set_target_distance_measurement(int16_t) {}

 protected:
  void vehicle_distance_(int16_t) {}
};

#endif

}  // namespace esphome::ratgdo
