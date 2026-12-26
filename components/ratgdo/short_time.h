#pragma once

#include <cstdint>

namespace esphome::ratgdo {

// When something happened, in 16 bits of millis() to save RAM. The age wraps after 65 s: only for a time that is
// looked at before that, or where a wrap does no harm
class ShortTime {
 public:
  void set(uint32_t now) { this->ms_ = now; }
  uint16_t age(uint32_t now) const { return now - this->ms_; }

 private:
  uint16_t ms_{0};
};

}  // namespace esphome::ratgdo
