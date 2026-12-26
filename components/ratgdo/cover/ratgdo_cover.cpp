#include "ratgdo_cover.h"
#include "../common.h"
#include "../ratgdo_state.h"
#include "esphome/core/log.h"

namespace esphome::ratgdo {

using namespace esphome::cover;

ESPHOME_LOG_TAG(TAG, "ratgdo.cover");

void RATGDOCover::dump_config() { LOG_COVER("", "RATGDO Cover", this); }

void RATGDOCover::setup() {
  auto state = this->restore_state_();
  if (state.has_value()) {
    this->parent_->door_position_restored(state.value().position);
#ifndef PROTOCOL_DRYCONTACT
    // Shown until the opener reports: a cover starts as open, and a Security+ 1.0 opener without a
    // wall panel says nothing for over 35 s. Not on dry contact, where a door between its limit
    // switches is never reported and would stay at the saved position
    this->position = state.value().position;
#endif
  }
}

void RATGDOCover::on_door_state(DoorState state) {
  const bool moving = state_moving(state);
  if (state_at_end(state)) {
    this->position = state == DoorState::OPEN ? COVER_OPEN : COVER_CLOSED;
  } else {
    this->position = this->parent_->door_position;
  }
  if (moving) {
    this->current_operation = state == DoorState::OPENING ? COVER_OPERATION_OPENING : COVER_OPERATION_CLOSING;
  } else {
    this->current_operation = COVER_OPERATION_IDLE;
  }
  this->publish_state(!moving);  // saved to flash at rest
}

CoverTraits RATGDOCover::get_traits() {
  auto traits = CoverTraits();
  traits.set_supports_stop(true);
  traits.set_supports_toggle(true);
  traits.set_supports_position(true);
  return traits;
}

void RATGDOCover::control(const CoverCall &call) {
  if (call.get_stop()) {
    this->parent_->door_stop();
  }
  if (call.get_toggle()) {
    this->parent_->door_toggle();
  }
  if (call.get_position().has_value()) {
    auto pos = *call.get_position();
    if (pos == COVER_OPEN) {
      this->parent_->door_open();
    } else if (pos == COVER_CLOSED) {
      this->parent_->door_close();
    } else {
      this->parent_->door_move_to_position(pos);
    }
  }
}

}  // namespace esphome::ratgdo
