#pragma once
#include <cstdint>
#include <new>
#include <type_traits>

namespace esphome::ratgdo {

void log_multiple_subscribers();
void log_observer_overflow();
// Calls publish(observable) from the main loop, once for all the changes of a loop iteration
void publish_deferred(const void *observable, void (*publish)(const void *));

// The callback that ESPHome generates for an automation: a function, or an object of one pointer
template<typename... Ts> class Callback {
 public:
  template<typename F> static Callback create(F fn) {
    static_assert(std::is_trivially_copyable_v<F> && sizeof(F) <= sizeof(void *),
                  "a callback has room for one pointer");
    Callback cb;
    cb.fn_ = [](const void *storage, Ts... args) {
      alignas(F) char buf[sizeof(F)];
      __builtin_memcpy(buf, storage, sizeof(F));
      (*std::launder(reinterpret_cast<F *>(buf)))(args...);
    };
    __builtin_memcpy(cb.storage_, &fn, sizeof(F));
    return cb;
  }

  void call(Ts... args) const { this->fn_(this->storage_, args...); }
  explicit operator bool() const { return this->fn_ != nullptr; }

 private:
  void (*fn_)(const void *, Ts...){nullptr};
  alignas(void *) uint8_t storage_[sizeof(void *)];  // read only once create() has filled it
};

// A value nothing subscribes to
template<typename T> class UnobservedValue {
 public:
  UnobservedValue(const T &value) : value_(value) {}

  template<typename U> UnobservedValue &operator=(U value) {
    if (value != this->value_) {
      this->value_ = value;
    }
    return *this;
  }

  T const &operator*() const { return this->value_; }

  template<typename F> void subscribe(F) { log_observer_overflow(); }

  void notify() const {}

 private:
  T value_;
};

// A value with one subscriber, the callback of an automation, called at once
template<typename T, bool Observed = true> class Observable {
 public:
  Observable(const T &value) : value_(value) {}

  template<typename U> Observable &operator=(U value) {
    if (value != this->value_) {
      this->value_ = value;
      this->notify();
    }
    return *this;
  }

  T const &operator*() const { return this->value_; }

  template<typename F> void subscribe(F observer) {
    if (this->observer_) {
      log_multiple_subscribers();
    }
    this->observer_ = Callback<T>::create(observer);
  }

  void notify() const {
    if (this->observer_) {
      this->observer_.call(this->value_);
    }
  }

 private:
  T value_;
  Callback<T> observer_;
};

template<typename T> class Observable<T, false> : public UnobservedValue<T> {
 public:
  using UnobservedValue<T>::UnobservedValue;
  using UnobservedValue<T>::operator=;
};

// A value read by the subscriber of another observable, which a change of it notifies
template<typename T, typename Source> class CompanionValue {
 public:
  CompanionValue(const T &value, const Source &observable) : value_(value), observable_(observable) {}

  template<typename U> CompanionValue &operator=(U value) {
    if (value != this->value_) {
      this->value_ = value;
      this->observable_.notify();
    }
    return *this;
  }
  // Without telling the subscriber
  void restore(const T &value) { this->value_ = value; }

  T const &operator*() const { return this->value_; }

 private:
  T value_;
  const Source &observable_;
};

// A value with one subscriber, a plain function called from the main loop
template<typename T, bool Observed = true> class SingleObservable {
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

  void subscribe(void (*fn)(T)) {
    if (this->fn_ != nullptr) {
      log_multiple_subscribers();
    }
    this->fn_ = fn;
  }

  void notify() const {
    if (this->fn_ != nullptr) {
      publish_deferred(this, [](const void *observable) {
        const auto *self = static_cast<const SingleObservable *>(observable);
        self->fn_(self->value_);
      });
    }
  }

 private:
  T value_;
  void (*fn_)(T){nullptr};
};

template<typename T> class SingleObservable<T, false> : public UnobservedValue<T> {
 public:
  using UnobservedValue<T>::UnobservedValue;
  using UnobservedValue<T>::operator=;
};

}  // namespace esphome::ratgdo
