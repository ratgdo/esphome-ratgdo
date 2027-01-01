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
  this->was_on_ = *this->parent_->light_state == LightState::ON;
  this->change_light_();
}

void CloseWarningLight::change_light_() {
  if (this->changes_left_ == 0) {
    return;
  }
  this->changes_left_--;
  // Not the opposite of what it is: the opener or someone else can have changed it
  this->parent_->set_light(this->was_on_ != this->flashed_());
  this->set_timeout(TIMEOUT_CHANGE, CHANGE_MS, [this] { this->change_light_(); });
}

void CloseWarningLight::stop_flashing_() {
  this->cancel_timeout(TIMEOUT_CHANGE);
  // Back to how it was. Not off while the door moves: the opener turned the light on for that
  if (this->flashed_() && (this->was_on_ || !state_moving(*this->parent_->door_state))) {
    this->parent_->set_light(this->was_on_);
  }
  this->changes_left_ = 0;
}

}  // namespace esphome::ratgdo
