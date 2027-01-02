#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"

#include <cstdint>

namespace esphome::ratgdo {

void log_no_room();
// Has the hub's loop() publish the value whose bit is at this place, once for all its changes until then. Not with a
// timer: each takes heap. The place, as it takes less flash in each call than the bit
void publish_later(uint8_t place);
// Clears that value's bit, and returns it: 0 if it was not set
uint32_t take_changed(uint8_t place);

// A value with one subscriber, a plain function called from the main loop. Generated code sets it before
// setup() runs (ObservingPublisher in __init__.py), so it is never null here.
// Bit is its own among the observed values (_emit_subscriber_defines() in __init__.py)
template<typename T, uint32_t Bit> class SingleObservable {
 public:
  SingleObservable(const T &value) : value_(value) {}

  template<typename U> SingleObservable &operator=(U value) {
    if (value != this->value_) {
      this->value_ = value;
      this->notify();
    }
    return *this;
  }

  T const &operator*() const { return this->value_; }

  void subscribe(void (*fn)(T)) { this->fn_ = fn; }

  void notify() const { publish_later(__builtin_ctz(Bit)); }

  static constexpr uint32_t BIT = Bit;
  void publish_if_changed() const {
    if (take_changed(__builtin_ctz(Bit))) {
      this->fn_(this->value_);
    }
  }

 private:
  T value_;
  void (*fn_)(T){nullptr};
};

// Nothing subscribes: only the value
template<typename T> class SingleObservable<T, 0> {
 public:
  SingleObservable(const T &value) : value_(value) {}

  template<typename U> SingleObservable &operator=(U value) {
    this->value_ = value;
    return *this;
  }

  T const &operator*() const { return this->value_; }

  void subscribe(void (*)(T)) { log_no_room(); }

  void notify() const {}

  static constexpr uint32_t BIT = 0;
  void publish_if_changed() const {}

 private:
  T value_;
};

// Publishes those of values that changed, in this order. They have to be all the observed ones.
// Each bit is taken at the value's turn: a value that an earlier publish changes again goes out once, with the new
// value, and one whose turn is over goes out in the next loop().
// Inlined into its one caller: passing the values takes flash
template<typename... Values> inline void ESPHOME_ALWAYS_INLINE publish_changed(const Values &...values) {
  static_assert((Values::BIT | ... | 0) == RATGDO_OBSERVED_BITS, "an observed value is missing");
  (values.publish_if_changed(), ...);
}

}  // namespace esphome::ratgdo
