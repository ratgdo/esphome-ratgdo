#include "hub_vehicle.h"

#ifdef RATGDO_USE_VEHICLE_SENSORS

#include "common.h"
#include "ratgdo.h"

#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo");

using namespace scheduler_ids;

static constexpr uint32_t CLEAR_PRESENCE = 60000;           // how long to keep arriving/leaving active
static constexpr uint32_t PRESENCE_DETECT_WINDOW = 300000;  // how long to calculate presence after door state change
// how long to keep presence window active after door reaches closed
static constexpr uint32_t PRESENCE_DETECT_WINDOW_AFTER_CLOSE = 15000;

// increasing these values increases reliability but also increases detection
// time
static constexpr int PRESENCE_DETECTION_ON_THRESHOLD = 5;  // Minimum percentage of valid in_range_ samples
                                                           // required to detect vehicle
static constexpr int PRESENCE_DETECTION_OFF_DEBOUNCE = 2;  // The number of consecutive in_range_ iterations that
                                                           // must be 0 before clearing vehicle detected state

RATGDOComponent *HubVehicle::hub_() { return static_cast<RATGDOComponent *>(this); }

void HubVehicle::vehicle_setup_() {
  this->hub_()->subscribe_door_state([this](DoorState state, float position) { this->door_changed_(state); });
}

void HubVehicle::set_window_end_(uint32_t ms) {
  this->hub_()->set_timeout(TIMEOUT_PRESENCE_DETECT_WINDOW, ms, [this] { this->window_active_ = false; });
}

void HubVehicle::door_changed_(DoorState state) {
  const DoorState last = this->last_door_state_;
  if (state == DoorState::CLOSED) {
    this->set_window_end_(PRESENCE_DETECT_WINDOW_AFTER_CLOSE);
  } else if (last == DoorState::CLOSED || (last != DoorState::UNKNOWN && !this->window_active_)) {
    // From CLOSED always a full window, also within the short one after the door closed
    this->window_active_ = true;
    this->set_window_end_(PRESENCE_DETECT_WINDOW);
  }
  this->last_door_state_ = state;
}

void HubVehicle::vehicle_distance_(int16_t distance) {
  this->in_range_ <<= 1;
  this->in_range_.set(0, distance <= *this->hub_()->target_distance_measurement);
  int percent = this->in_range_.count() * 100 / this->in_range_.size();

  if (percent >= PRESENCE_DETECTION_ON_THRESHOLD && *this->vehicle_detected_state != VehicleDetectedState::YES) {
    this->vehicle_detected_state = VehicleDetectedState::YES;
    this->presence_change_(true);
  }

  if (percent == 0 && *this->vehicle_detected_state == VehicleDetectedState::YES) {
    this->presence_off_counter_++;
    ESP_LOG_DISTANCE(TAG, "Off counter: %d", this->presence_off_counter_);

    if (this->presence_off_counter_ / this->in_range_.size() >= PRESENCE_DETECTION_OFF_DEBOUNCE) {
      this->presence_off_counter_ = 0;
      this->vehicle_detected_state = VehicleDetectedState::NO;
      this->presence_change_(false);
    }
  }

  if (percent != this->last_presence_percent_) {
    ESP_LOG_DISTANCE(TAG, "pct_in_range: %d (%zu/%zu)", percent, this->in_range_.count(), this->in_range_.size());
    this->last_presence_percent_ = percent;
    this->presence_off_counter_ = 0;
  }
}

void HubVehicle::presence_change_(bool detected) {
  ESP_LOG1(TAG, "Presence change: detected=%d window_active=%d", detected, this->window_active_);
  if (!this->window_active_) {
    return;
  }
  // Arriving and leaving are mutually exclusive: each change sets both, and the one timeout clears both
  this->vehicle_arriving_state = detected ? VehicleArrivingState::YES : VehicleArrivingState::NO;
  this->vehicle_leaving_state = detected ? VehicleLeavingState::NO : VehicleLeavingState::YES;
  this->hub_()->set_timeout(TIMEOUT_CLEAR_PRESENCE, CLEAR_PRESENCE, [this] {
    this->vehicle_arriving_state = VehicleArrivingState::NO;
    this->vehicle_leaving_state = VehicleLeavingState::NO;
  });
  // if the door is closed, clear the presence detect window since a vehicle
  // can't be arriving or leaving with the door shut
  if (*this->hub_()->door_state == DoorState::CLOSED) {
    this->window_active_ = false;
    this->hub_()->cancel_timeout(TIMEOUT_PRESENCE_DETECT_WINDOW);
  }
}

}  // namespace esphome::ratgdo

#endif
