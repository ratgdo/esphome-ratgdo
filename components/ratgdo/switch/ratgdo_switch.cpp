#include "ratgdo_switch.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

ESPHOME_LOG_TAG(TAG, "ratgdo.switch");

#ifdef RATGDO_USE_ENCODER
// As the encoder's KEY (door_encoder_impl.h): the same value as fnv1_hash(), or the saved setting is lost
static constexpr uint32_t REVERSE_ENCODER_KEY = fnv1_hash_extend(FNV1_OFFSET_BASIS, "ratgdo_reverse_encoder");
static_assert(REVERSE_ENCODER_KEY == 0xc6159a5c);
#endif

void RATGDOSwitch::dump_config() {
  LOG_SWITCH("", "RATGDO Switch", this);
#ifdef RATGDO_USE_ENCODER
  if (this->switch_type_ == SwitchType::RATGDO_REVERSE_ENCODER) {
    ESP_LOGCONFIG(TAG, "  Type: Reverse Encoder");
    return;
  }
#endif
  ESP_LOGCONFIG(TAG, "  Type: LED");
}

void RATGDOSwitch::setup() {
#ifdef RATGDO_USE_ENCODER
  if (this->switch_type_ == SwitchType::RATGDO_REVERSE_ENCODER) {
    this->pref_ = global_preferences->make_preference<bool>(REVERSE_ENCODER_KEY);
    bool stored = false;
    if (!this->pref_.load(&stored)) {
      ESP_LOGW(TAG, "Failed to load reverse_encoder preference. Defaulting to false.");
    }
    this->parent_->set_reverse_encoder(stored);
    this->publish_state(stored);
    return;
  }
#endif
  this->pin_->setup();
  this->restore(false);  // the pin of an ESP32 can still be on from before a restart
}

void RATGDOSwitch::write_state(bool state) {
#ifdef RATGDO_USE_ENCODER
  if (this->switch_type_ == SwitchType::RATGDO_REVERSE_ENCODER) {
    if (!this->pref_.save(&state)) {
      ESP_LOGW(TAG, "Failed to save reverse_encoder preference.");
      return;
    }
    this->parent_->set_reverse_encoder(state);
    this->parent_->recalculate_encoder_state();
    this->publish_state(state);
    return;
  }
#endif
  this->pin_->digital_write(state);
  this->publish_state(state);
}

}  // namespace esphome::ratgdo
