#include "ratgdo_reverse_encoder_switch.h"
#include "../common.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.switch");

// As the encoder's KEY (door_encoder_impl.h): the same value as fnv1_hash(), or the saved setting is lost
static constexpr uint32_t REVERSE_ENCODER_KEY = fnv1_hash_extend(FNV1_OFFSET_BASIS, "ratgdo_reverse_encoder");
static_assert(REVERSE_ENCODER_KEY == 0xc6159a5c);

void RATGDOReverseEncoderSwitch::dump_config() {
  LOG_SWITCH("", "RATGDO Switch", this);
  ESP_LOGCONFIG(TAG, "  Type: Reverse Encoder");
}

// Without an encoder the switch does nothing. On ESP8266 a saved value's slot follows the order preferences
// are made in: one made here would shift those after it, and their values would be lost
void RATGDOReverseEncoderSwitch::setup() {
  if constexpr (!ENCODER_FITTED) {
    return;
  }
  this->pref_ = global_preferences->make_preference<bool>(REVERSE_ENCODER_KEY);
  bool stored = false;
  if (!this->pref_.load(&stored)) {
    ESP_LOGW(TAG, "Failed to load reverse_encoder preference. Defaulting to false.");
  }
  this->parent_->set_reverse_encoder(stored);
  this->publish_state(stored);
}

void RATGDOReverseEncoderSwitch::write_state(bool state) {
  if constexpr (!ENCODER_FITTED) {
    return;
  }
  if (!this->pref_.save(&state)) {
    ESP_LOGW(TAG, "Failed to save reverse_encoder preference.");
    return;
  }
  this->parent_->set_reverse_encoder(state);
  this->parent_->recalculate_encoder_state();
  this->publish_state(state);
}

}  // namespace esphome::ratgdo
