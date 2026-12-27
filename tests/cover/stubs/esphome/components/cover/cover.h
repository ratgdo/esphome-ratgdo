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
      this->last_saved = this->position;
    }
  }

  float position{COVER_OPEN};
  CoverOperation current_operation{COVER_OPERATION_IDLE};
  int publishes{0};
  float last_saved{-1.0f};
  optional<CoverRestoreState> saved;

 protected:
  virtual void control(const CoverCall &call) = 0;
  optional<CoverRestoreState> restore_state_() { return this->saved; }
};

}  // namespace esphome::cover
