#include "ratgdo_number.h"
#include "../ratgdo_state.h"
#include "esphome/core/helpers.h"

namespace esphome::ratgdo {

#ifndef PROTOCOL_DRYCONTACT
// The bits below CLIENT_ID_STEP hold CLIENT_ID_BASE; number/__init__.py has the same step and range
static constexpr uint32_t CLIENT_ID_STEP = 0x1000;
// Limits a random client ID to what a float holds exactly
static constexpr uint32_t CLIENT_ID_RANDOM_STEPS = 0x7FF;

static bool is_client_id(uint32_t client_id) { return client_id % CLIENT_ID_STEP == CLIENT_ID_BASE; }

// Rounds up to the next client ID
static uint32_t normalize_client_id(uint32_t client_id) {
  return (client_id + CLIENT_ID_STEP - 1 - CLIENT_ID_BASE) / CLIENT_ID_STEP * CLIENT_ID_STEP + CLIENT_ID_BASE;
}
#endif

void RATGDONumber::setup() {
  this->pref_ = this->make_entity_preference<float>();
  float value;
  // A duration learned while millis() started again at 0 was saved as a value below 0, which no number allows.
  // For a duration 0 means unknown, so ratgdo learns it again
  if (!this->pref_.load(&value) || value < 0) {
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
      value = static_cast<uint8_t>(value);  // whole seconds, as shown and saved
      this->parent_->set_closing_delay(value);
      break;
#endif
#ifndef PROTOCOL_DRYCONTACT
    case RATGDO_CLIENT_ID: {
      const uint32_t client_id = normalize_client_id(static_cast<uint32_t>(value));
      this->parent_->set_client_id(client_id);
      value = client_id;
      break;
    }
#endif
#ifdef RATGDO_USE_DISTANCE_SENSOR
    case RATGDO_TARGET_DISTANCE_MEASUREMENT:
      this->parent_->set_target_distance_measurement(value);
      break;
#endif
  }
  this->update_state(value);
}

}  // namespace esphome::ratgdo
