#include "hub_vehicle.h"

#include "common.h"
#include "ratgdo.h"
#include "scheduler_ids.h"

#include "esphome/core/log.h"

#include <algorithm>
#include <cstddef>

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo");

using namespace scheduler_ids;

static constexpr uint32_t CLEAR_PRESENCE = 60000;           // how long to keep arriving/leaving active
static constexpr uint32_t PRESENCE_DETECT_WINDOW = 300000;  // how long to calculate presence after door state change
// how long to keep presence window active after door reaches closed
static constexpr uint32_t PRESENCE_DETECT_WINDOW_AFTER_CLOSE = 15000;
// How long after an obstruction event to fast-track departure
static constexpr uint32_t PRESENCE_OBSTRUCTION_TIMEOUT = 15000;
// Minimum time in NO before allowing YES again, to keep hysteresis after clearing in_range_
static constexpr uint32_t PRESENCE_OFF_HOLD_MS = 3000;

// increasing these values increases reliability but also increases detection
// time
static constexpr int PRESENCE_DETECTION_ON_THRESHOLD = 5;  // Minimum percentage of valid in_range_ samples
                                                           // required to detect vehicle
// Out-of-range sample thresholds to clear vehicle_detected_state by pre-movement noise tier
static constexpr int OFF_SAMPLES_DEFAULT = 256;
static constexpr int OFF_SAMPLES_SMOOTH = 60;
static constexpr int OFF_SAMPLES_JITTERY = 768;
static constexpr int OFF_SAMPLES_OBSTRUCTION_MIN = 15;
static constexpr int OFF_SAMPLES_OBSTRUCTION_DIVISOR = 3;
// Decay per in-range sample (aligned with PRESENCE_DETECTION_ON_THRESHOLD = 5%: 100 / 5 = 20)
static constexpr int OFF_IN_RANGE_PENALTY = 100 / PRESENCE_DETECTION_ON_THRESHOLD;

// Pre-movement bit-transition counts across the 256-sample history
static constexpr int16_t NOISE_FLOOR_UNSET = -1;
static constexpr int16_t NOISE_FLOOR_SMOOTH = 2;
static constexpr int16_t NOISE_FLOOR_JITTERY = 10;

RATGDOComponent *HubVehicle::hub_() { return static_cast<RATGDOComponent *>(this); }

void HubVehicle::set_window_end_(uint32_t ms) {
  this->hub_()->set_timeout(TIMEOUT_PRESENCE_DETECT_WINDOW, ms, [this] { this->window_active_ = false; });
}

void HubVehicle::measure_presence_noise_() {
  if (*this->vehicle_detected_state != VehicleDetectedState::YES || this->sample_count_ < this->in_range_.size()) {
    return;
  }
  int16_t transitions = 0;
  for (size_t i = 0; i < this->in_range_.size() - 1; i++) {
    if (this->in_range_.test(i) != this->in_range_.test(i + 1)) {
      transitions++;
    }
  }
  this->noise_floor_ = transitions;
  ESP_LOGD(TAG, "Pre-movement presence noise: %d transitions", this->noise_floor_);
}

int HubVehicle::required_off_samples_() const {
  int required = OFF_SAMPLES_DEFAULT;
  if (this->noise_floor_ != NOISE_FLOOR_UNSET) {
    if (this->noise_floor_ <= NOISE_FLOOR_SMOOTH) {
      required = OFF_SAMPLES_SMOOTH;
    } else if (this->noise_floor_ >= NOISE_FLOOR_JITTERY) {
      required = OFF_SAMPLES_JITTERY;
    }
  }
  if (this->obstruction_recent_) {
    required = std::max(OFF_SAMPLES_OBSTRUCTION_MIN, required / OFF_SAMPLES_OBSTRUCTION_DIVISOR);
  }
  return required;
}

void HubVehicle::door_changed(DoorState state) {
  const DoorState last = this->last_door_state_;
  if (state == DoorState::OPENING && last != DoorState::OPENING) {
    this->measure_presence_noise_();
  }
  if (state == DoorState::CLOSED) {
    this->set_window_end_(PRESENCE_DETECT_WINDOW_AFTER_CLOSE);
  } else if (last == DoorState::CLOSED || (last != DoorState::UNKNOWN && !this->window_active_)) {
    // From CLOSED always a full window, also within the short one after the door closed
    this->window_active_ = true;
    this->set_window_end_(PRESENCE_DETECT_WINDOW);
  }
  this->last_door_state_ = state;
}

void HubVehicle::obstruction_changed(ObstructionState state) {
  if (state == ObstructionState::OBSTRUCTED && *this->vehicle_detected_state == VehicleDetectedState::YES) {
    this->obstruction_recent_ = true;
    this->hub_()->set_timeout(TIMEOUT_PRESENCE_OBSTRUCTION, PRESENCE_OBSTRUCTION_TIMEOUT,
                              [this] { this->obstruction_recent_ = false; });
  }
}

void HubVehicle::vehicle_distance_(int16_t distance) {
  const bool in_range_now = distance <= this->target_distance_;
  this->in_range_ <<= 1;
  this->in_range_.set(0, in_range_now);
  if (this->sample_count_ < this->in_range_.size()) {
    this->sample_count_++;
  }

  const int percent = static_cast<int>(this->in_range_.count() * 100 / this->in_range_.size());
  if (percent != this->last_presence_percent_) {
    ESP_LOG_DISTANCE(TAG, "pct_in_range: %d (%zu/%zu)", percent, this->in_range_.count(), this->in_range_.size());
    this->last_presence_percent_ = percent;
  }

  if (*this->vehicle_detected_state != VehicleDetectedState::YES) {
    if (!this->off_hold_ && in_range_now && percent >= PRESENCE_DETECTION_ON_THRESHOLD) {
      this->out_of_range_counter_ = 0;
      this->noise_floor_ = NOISE_FLOOR_UNSET;
      this->obstruction_recent_ = false;
      this->hub_()->cancel_timeout(TIMEOUT_PRESENCE_OBSTRUCTION);
      this->presence_change_(VehicleDetectedState::YES);
    }
    return;
  }

  if (!in_range_now) {
    this->out_of_range_counter_++;
    ESP_LOG_DISTANCE(TAG, "Off counter: %d", this->out_of_range_counter_);
  } else {
    this->out_of_range_counter_ = std::max<int16_t>(0, this->out_of_range_counter_ - OFF_IN_RANGE_PENALTY);
  }

  if (this->out_of_range_counter_ >= this->required_off_samples_()) {
    this->out_of_range_counter_ = 0;
    this->in_range_.reset();
    this->sample_count_ = 0;
    this->off_hold_ = true;
    this->hub_()->set_timeout(TIMEOUT_PRESENCE_OFF_HOLD, PRESENCE_OFF_HOLD_MS, [this] { this->off_hold_ = false; });
    this->presence_change_(VehicleDetectedState::NO);
  }
}

void HubVehicle::presence_change_(VehicleDetectedState state) {
  this->vehicle_detected_state = state;
  const bool detected = state == VehicleDetectedState::YES;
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
