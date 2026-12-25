#include "ratgdo_number.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

#include <cmath>

namespace esphome::ratgdo {

#ifndef PROTOCOL_DRYCONTACT
// The bits below CLIENT_ID_STEP hold CLIENT_ID_BASE; number/__init__.py has the same step and range
static constexpr uint32_t CLIENT_ID_STEP = 0x1000;
// Limits a random client ID to what a float holds exactly
static constexpr uint32_t CLIENT_ID_RANDOM_STEPS = 0x7FF;

static bool is_client_id(float value) { return static_cast<uint32_t>(value) % CLIENT_ID_STEP == CLIENT_ID_BASE; }

static float normalize_client_id(float client_id) {
  if (!is_client_id(client_id)) {
    client_id = std::ceil((client_id - CLIENT_ID_BASE) / CLIENT_ID_STEP) * CLIENT_ID_STEP + CLIENT_ID_BASE;
  }
  return client_id;
}
#endif

ESPHOME_LOG_TAG(TAG, "ratgdo.number");

void RATGDONumber::dump_config() {
  LOG_NUMBER("", "RATGDO Number", this);
  switch (this->number_type_) {
#ifndef PROTOCOL_DRYCONTACT
    case RATGDO_CLIENT_ID:
      ESP_LOGCONFIG(TAG, " Type: Client ID");
      break;
    case RATGDO_ROLLING_CODE_COUNTER:
      ESP_LOGCONFIG(TAG, "  Type: Rolling Code Counter");
      break;
#endif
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
  this->pref_ = this->make_entity_preference<float>();
  float value;
  if (!this->pref_.load(&value)) {
    value = 0;
  }
#ifndef PROTOCOL_DRYCONTACT
  // None saved yet, or one that does not end in CLIENT_ID_BASE
  if (this->number_type_ == RATGDO_CLIENT_ID && !is_client_id(value)) {
    value = random_uint32() % CLIENT_ID_RANDOM_STEPS * CLIENT_ID_STEP + CLIENT_ID_BASE;
  }
#endif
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
#ifndef PROTOCOL_DRYCONTACT
    case RATGDO_ROLLING_CODE_COUNTER:
      this->parent_->set_rolling_code_counter(static_cast<uint32_t>(value));
      break;
#endif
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
#ifndef PROTOCOL_DRYCONTACT
    case RATGDO_CLIENT_ID:
      value = normalize_client_id(value);
      this->parent_->set_client_id(static_cast<uint32_t>(value));
      break;
#endif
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
