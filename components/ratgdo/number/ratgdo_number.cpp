#include "ratgdo_number.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

#include <cmath>

namespace esphome::ratgdo {

// The bits below CLIENT_ID_STEP hold CLIENT_ID_BASE; number/__init__.py has the same step and range
static constexpr uint32_t CLIENT_ID_BASE_BITS = 12;
static constexpr uint32_t CLIENT_ID_STEP = 1 << CLIENT_ID_BASE_BITS;
static constexpr uint32_t CLIENT_ID_BASE_MASK = CLIENT_ID_STEP - 1;
// Limits a random client ID to what a float holds exactly
static constexpr uint32_t CLIENT_ID_RANDOM_STEPS = 0x7FF;

float normalize_client_id(float client_id) {
  uint32_t int_value = static_cast<uint32_t>(client_id);
  if ((int_value & CLIENT_ID_BASE_MASK) != CLIENT_ID_BASE) {
    client_id = std::ceil((client_id - CLIENT_ID_BASE) / CLIENT_ID_STEP) * CLIENT_ID_STEP + CLIENT_ID_BASE;
  }
  return client_id;
}

ESPHOME_LOG_TAG(TAG, "ratgdo.number");

void RATGDONumber::dump_config() {
  LOG_NUMBER("", "RATGDO Number", this);
  switch (this->number_type_) {
    case RATGDO_CLIENT_ID:
      ESP_LOGCONFIG(TAG, " Type: Client ID");
      break;
    case RATGDO_ROLLING_CODE_COUNTER:
      ESP_LOGCONFIG(TAG, "  Type: Rolling Code Counter");
      break;
    case RATGDO_OPENING_DURATION:
      ESP_LOGCONFIG(TAG, "  Type: Opening Duration");
      break;
    case RATGDO_CLOSING_DURATION:
      ESP_LOGCONFIG(TAG, "  Type: Closing Duration");
      break;
#ifdef RATGDO_USE_CLOSING_DELAY
    case RATGDO_CLOSING_DELAY:
      ESP_LOGCONFIG(TAG, "  Type: Closing Delay");
      break;
#endif
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
      ESP_LOGCONFIG(TAG, " Type: Target Distance Measurement");
      break;
#endif
    default:
      break;
  }
}

void RATGDONumber::setup() {
  float value;
  this->pref_ = this->make_entity_preference<float>();
  if (!this->pref_.load(&value)) {
    if (this->number_type_ == RATGDO_CLIENT_ID) {
      value = ((random_uint32() + 1) % CLIENT_ID_RANDOM_STEPS) << CLIENT_ID_BASE_BITS | CLIENT_ID_BASE;
    } else {
      value = 0;
    }
  } else {
    if (this->number_type_ == RATGDO_CLIENT_ID) {
      uint32_t int_value = static_cast<uint32_t>(value);
      if ((int_value & CLIENT_ID_BASE_MASK) != CLIENT_ID_BASE) {
        value = ((random_uint32() + 1) % CLIENT_ID_RANDOM_STEPS) << CLIENT_ID_BASE_BITS | CLIENT_ID_BASE;
        this->pref_.save(&value);
      }
    }
  }
  this->control(value);
}

void RATGDONumber::update_state(float value) {
  if (value == this->state) {
    return;
  }
  this->pref_.save(&value);
  this->publish_state(value);
}

void RATGDONumber::control(float value) {
  switch (this->number_type_) {
    case RATGDO_ROLLING_CODE_COUNTER:
      this->parent_->set_rolling_code_counter(static_cast<uint32_t>(value));
      break;
    case RATGDO_OPENING_DURATION:
      this->parent_->set_opening_duration(value);
      break;
    case RATGDO_CLOSING_DURATION:
      this->parent_->set_closing_duration(value);
      break;
#ifdef RATGDO_USE_CLOSING_DELAY
    case RATGDO_CLOSING_DELAY:
      this->parent_->set_closing_delay(value);
      break;
#endif
    case RATGDO_CLIENT_ID:
      value = normalize_client_id(value);
      this->parent_->set_client_id(static_cast<uint32_t>(value));
      break;
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
      this->parent_->set_target_distance_measurement(value);
      break;
#endif
    default:
      break;
  }
  this->update_state(value);
}

}  // namespace esphome::ratgdo
