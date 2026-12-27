#pragma once
// Stand-in for ESPHome's cover.h: what ratgdo_cover uses, a saved state the test sets, and a Cover
// that counts each publish_state(). As in ESPHome, a cover starts at COVER_OPEN.
#include "esphome/core/optional.h"

#define LOG_COVER(prefix, type, obj)

namespace esphome::cover {

const float COVER_OPEN = 1.0f;
const float COVER_CLOSED = 0.0f;

enum CoverOperation {
  COVER_OPERATION_IDLE = 0,
  COVER_OPERATION_OPENING,
  COVER_OPERATION_CLOSING,
};

struct CoverRestoreState {
  float position;
  float tilt;
};

// The preference the state is saved to
struct Saved {
  float position{-1.0f};
  bool save(const CoverRestoreState *state) {
    this->position = state->position;
    return true;
  }
};

class CoverTraits {
 public:
  void set_supports_stop(bool) {}
  void set_supports_toggle(bool) {}
  void set_supports_position(bool) {}
};

class CoverCall {
 public:
  bool get_stop() const { return false; }
  optional<bool> get_toggle() const { return {}; }
  optional<float> get_position() const { return {}; }
};

class Cover {
 public:
  virtual ~Cover() = default;
  virtual CoverTraits get_traits() = 0;
  void publish_state(bool save) {
    this->publishes++;
    if (save) {
      this->rtc_.position = this->position;
    }
  }

  float position{COVER_OPEN};
  CoverOperation current_operation{COVER_OPERATION_IDLE};
  int publishes{0};
  optional<CoverRestoreState> saved;
  float saved_position() const { return this->rtc_.position; }

 protected:
  virtual void control(const CoverCall &call) = 0;
  optional<CoverRestoreState> restore_state_() { return this->saved; }

  Saved rtc_;
};

}  // namespace esphome::cover
