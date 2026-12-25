#pragma once

#ifdef PROTOCOL_DRYCONTACT

#include "ratgdo_state.h"

#include <cstdint>

namespace esphome::ratgdo::dry_contact {

// How long the wall button must read the same before it is reported: its contacts bounce
static constexpr uint32_t WALL_BUTTON_DEBOUNCE_MS = 50;
static_assert(WALL_BUTTON_DEBOUNCE_MS < (1u << 16), "the read time is kept in 16 bits");

// The wall button on the control line, debounced. ratgdo's own press shorts the same line, so it is not
// read then
class WallButton {
 public:
  // A read of the line, with the state reported last: true when state has lasted long enough to be reported.
  // A line with no voltage, as with nothing wired to it, reads pressed: no press counts until the line was
  // idle once (reported no longer UNKNOWN)
  bool read(ButtonState state, ButtonState reported, uint32_t now) {
    if (state == ButtonState::RELEASED) {
      this->held_over_ = false;
    }
    if (state == reported || (state == ButtonState::PRESSED && reported == ButtonState::UNKNOWN)) {
      this->pending_ = false;
      return false;
    }
    if (!this->pending_) {
      this->pending_ = true;
      this->since_ms_ = now;
      return false;
    }
    if (static_cast<uint16_t>(now - this->since_ms_) < WALL_BUTTON_DEBOUNCE_MS) {
      return false;
    }
    this->pending_ = false;
    return true;
  }
  // ratgdo presses: the debounce starts afresh after it
  void own_press() {
    this->pending_ = false;
    this->held_over_ = true;
  }
  // Not read released since ratgdo's own press: a button held through it gave the opener no press of its own
  bool held_over() const { return this->held_over_; }

 private:
  uint16_t since_ms_{0};  // when a read other than the reported state first appeared
  bool pending_ : 1 {};   // such a read is being debounced
  bool held_over_ : 1 {};
};

}  // namespace esphome::ratgdo::dry_contact

#endif  // PROTOCOL_DRYCONTACT
