#include "press_while_closing_select.h"

#include "esphome/core/application.h"

#ifdef RATGDO_USE_PRESS_WHILE_CLOSING
namespace esphome::ratgdo {

void PressWhileClosingSelect::setup() {
  // Last of all saved values: on ESP8266 the ones after it, Wi-Fi's among them, would move in flash, and a release
  // built with an ESPHome before 2027.1.0 does not find moved values when a user goes back to it
  if (!App.is_setup_complete()) {
    this->parent_->defer([this] { this->setup(); });
    return;
  }
  this->pref_ = this->make_entity_preference<uint8_t>();
  uint8_t index = 0;  // PressWhileClosing::NOT_SET
  this->pref_.load(&index);
  this->control(index);
}

void PressWhileClosingSelect::control(size_t index) {
  const uint8_t saved = index;
  this->pref_.save(&saved);
  this->parent_->set_press_while_closing(static_cast<PressWhileClosing>(index));
  this->publish_state(index);
}

}  // namespace esphome::ratgdo
#endif
