#pragma once

namespace esphome::ratgdo {

void log_no_room();
// Calls publish(observable) from the main loop, once for all the changes of a loop iteration
void publish_deferred(const void *observable, void (*publish)(const void *));

// A value with one subscriber, a plain function called from the main loop. Generated code sets it before
// setup() runs (ObservingPublisher in __init__.py), so it is never null here
template<typename T, bool Observed> class SingleObservable {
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

  void notify() const {
    publish_deferred(this, [](const void *observable) {
      const auto *self = static_cast<const SingleObservable *>(observable);
      self->fn_(self->value_);
    });
  }

 private:
  T value_;
  void (*fn_)(T){nullptr};
};

// Nothing subscribes: only the value
template<typename T> class SingleObservable<T, false> {
 public:
  SingleObservable(const T &value) : value_(value) {}

  template<typename U> SingleObservable &operator=(U value) {
    this->value_ = value;
    return *this;
  }

  T const &operator*() const { return this->value_; }

  void subscribe(void (*)(T)) { log_no_room(); }

  void notify() const {}

 private:
  T value_;
};

}  // namespace esphome::ratgdo
