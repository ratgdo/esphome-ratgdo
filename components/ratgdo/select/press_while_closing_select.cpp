#include "press_while_closing_select.h"

#ifdef RATGDO_USE_PRESS_WHILE_CLOSING
namespace esphome::ratgdo {

void PressWhileClosingSelect::setup() {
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
