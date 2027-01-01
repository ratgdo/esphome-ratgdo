#include "close_warning_light.h"

namespace esphome::ratgdo {

static constexpr uint32_t TIMEOUT_CHANGE = 0;
static constexpr uint32_t CHANGE_MS = 1000;

void CloseWarningLight::write_state(bool state) {
  if (!state) {
    this->stop_flashing_();
  }
  this->publish_state(state);
}

void CloseWarningLight::on_door_action_delayed(DoorActionDelayed state) {
  this->stop_flashing_();                                  // also when a new delay took the place of the last one
  const uint8_t delay_s = this->parent_->closing_delay();  // 0 when it was changed since the delay began
  if (state != DoorActionDelayed::YES || !this->state || delay_s == 0 ||
      *this->parent_->light_state == LightState::UNKNOWN) {
    return;
  }
  // An even number, so the light ends as it was. The last is two seconds or more before the door command: on
  // Security+ 1.0 a light press and its releases take most of a second, and the door's press must not come between
  this->changes_left_ = (delay_s - 1) & ~1;
  this->change_light_();
}

void CloseWarningLight::change_light_() {
  if (this->changes_left_ == 0) {
    return;
  }
  this->changes_left_--;
  this->parent_->set_light(*this->parent_->light_state == LightState::OFF);
  this->set_timeout(TIMEOUT_CHANGE, CHANGE_MS, [this] { this->change_light_(); });
}

void CloseWarningLight::stop_flashing_() {
  this->cancel_timeout(TIMEOUT_CHANGE);
  // Back to how it was, when it is not
  this->changes_left_ &= 1;
  this->change_light_();
}

}  // namespace esphome::ratgdo
