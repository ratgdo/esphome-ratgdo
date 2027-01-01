#pragma once

namespace esphome::ratgdo {

// Calls publish(observable) from the main loop, once for all the changes of a loop iteration
void publish_deferred(const void *observable, void (*publish)(const void *));

// A hub value and the generated function that gets its changes from the main loop (publishers.h). That function
// exists only for an Observed value, one an entity shows; nothing else may name it
template<typename T, bool Observed, void (*Publish)(T)> class SingleObservable {
 public:
  SingleObservable(const T &value) : value_(value) {}

  template<typename U> SingleObservable &operator=(U value) {
    if constexpr (Observed) {
      if (value == this->value_) {
        return *this;
      }
    }
    this->value_ = value;
    this->notify();
    return *this;
  }

  T const &operator*() const { return this->value_; }

  void notify() const {
    if constexpr (Observed) {
      publish_deferred(
          this, [](const void *observable) { Publish(static_cast<const SingleObservable *>(observable)->value_); });
    }
  }

 private:
  T value_;
};

}  // namespace esphome::ratgdo
