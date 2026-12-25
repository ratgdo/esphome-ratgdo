#pragma once

// Secplus1Door's obstruction sources: the beam pin and the opener's answer to the wall panel's 0x39
// poll, shown together. These definitions are compiled once, with DoorControl's, by door_control.cpp, which
// defines RATGDO_SECPLUS1_OBSTRUCTION_IMPL (the guard keeps them out of ESPHome's main.cpp).
// The hub, which shows the result, lets Secplus1Door in as a friend.

#ifdef RATGDO_SECPLUS1_OBSTRUCTION_IMPL

#include "secplus1_door.h"

namespace esphome::ratgdo::secplus1 {

template<typename Host>
template<typename Door>
ObstructionState Secplus1Door<Host>::pin_obstruction_state(Door &door, bool obstructed) {
  door.protocol_.flags_.obstruction_pin = obstructed;
  return door.protocol_.obstruction_shown_();
}

template<typename Host> void Secplus1Door<Host>::opener_obstruction(ObstructionState obstruction_state) {
  this->flags_.obstruction_opener = obstruction_state == ObstructionState::OBSTRUCTED;
  this->obstruction_opener_ms_ = static_cast<uint16_t>(millis());
  this->parent_()->received(obstruction_state);  // shown only until the pin is detected
  this->publish_obstruction_sources_();
}

template<typename Host> void Secplus1Door<Host>::drop_opener_obstruction() {
  if (this->flags_.obstruction_opener) {
    this->flags_.obstruction_opener = false;
    this->publish_obstruction_sources_();
  }
}

// The wait behind a STOP restarts rather than moving back by the slot (the scheduler gives no time
// left, and a deadline would cost RAM): it ends STOP_ANSWER_WAIT_MS after the last byte the
// queue put in a poll's place, which leaves time for two polls once the queue drains. Only a byte
// sent restarts it, and bytes come only from presses, so it outlasts that only while presses keep
// coming; the queue drains a few slots after they stop. A bare STOP keeps its first expiry, as in
// DoorControl::set_pending_()
template<typename Host> void Secplus1Door<Host>::poll_slot_taken() {
  const DoorPending pending = this->parent_()->door_pending_;
  if (pending != DoorPending::NONE && pending != DoorPending::STOP) {
    this->parent_()->arm_pending_expiry_();
  }
  if (this->flags_.obstruction_opener) {
    this->obstruction_opener_ms_ = static_cast<uint16_t>(millis());
  }
}

template<typename Host> ObstructionState Secplus1Door<Host>::obstruction_shown_() const {
  // Read on its own: in one expression GCC loads the two flags as a word instead of a byte on ESP8266
  const bool pin = this->flags_.obstruction_pin;
  return pin || this->flags_.obstruction_opener ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
}

template<typename Host> void Secplus1Door<Host>::publish_obstruction_sources_() {
  if (this->parent_()->flags_.obstruction_sensor_detected) {
    this->parent_()->obstruction_state = this->obstruction_shown_();
  }
}

}  // namespace esphome::ratgdo::secplus1

#endif  // RATGDO_SECPLUS1_OBSTRUCTION_IMPL
