#pragma once
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>
#include <utility>

#include "esphome/core/application.h"

namespace esphome::ratgdo {

void log_multiple_subscribers();
void log_observer_overflow();

// Lightweight type-erased callback (16 bytes on 32-bit).
// For small trivially-copyable callables (like [this], [this, f], or [this, f, id] lambdas),
// stores the callable inline — zero heap allocation.
// Supports up to 3 * sizeof(void*) bytes (12 bytes on 32-bit, 24 on 64-bit).
inline constexpr size_t CALLBACK_STORAGE_SIZE = 3 * sizeof(void *);

template<typename... Ts> struct Callback {
  using fn_t = void (*)(const void *, Ts...);
  fn_t fn_{nullptr};
  alignas(void *) uint8_t storage_[CALLBACK_STORAGE_SIZE];  // read only once create() has filled it

  void call(Ts... args) const { this->fn_(this->storage_, args...); }
  explicit operator bool() const { return this->fn_ != nullptr; }

  template<typename F> static Callback create(F &&f) {
    Callback cb;
    using Decay = std::decay_t<F>;
    static_assert(!std::is_function_v<std::remove_reference_t<F>>, "Pass function pointers, not function references");
    static_assert(std::is_trivially_copyable_v<Decay>,
                  "Observable callbacks must be trivially copyable (e.g. [this] lambdas)");
    static_assert(sizeof(Decay) <= CALLBACK_STORAGE_SIZE,
                  "Observable callbacks must fit in storage (capture at most 3 pointers)");
    cb.fn_ = [](const void *storage, Ts... args) {
      alignas(Decay) char buf[sizeof(Decay)];
      __builtin_memcpy(buf, storage, sizeof(Decay));
      (*std::launder(reinterpret_cast<Decay *>(buf)))(args...);
    };
    __builtin_memcpy(cb.storage_, &f, sizeof(Decay));
    return cb;
  }
};

// Primary template for observable with subscribers.
template<typename T, uint8_t MaxObservers> class Observable {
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

  template<typename F> void subscribe(F &&observer) {
    if (this->count_ >= MaxObservers) {
      log_observer_overflow();
      return;
    }
    this->observers_[this->count_++] = Callback<T>::create(std::forward<F>(observer));
  }

  void notify() const {
    for (uint8_t i = 0; i < this->count_; i++) {
      this->observers_[i].call(this->value_);
    }
  }

  uint8_t count() const { return this->count_; }

 private:
  T value_;
  // Next to value_, so a one-byte T shares its padding instead of a word after the array
  uint8_t count_{0};
  Callback<T> observers_[MaxObservers];  // no { }, which would clear the storage first
};

// Specialization for zero subscribers — no array, no count, notify is a no-op.
template<typename T> class Observable<T, 0> {
 public:
  Observable(const T &value) : value_(value) {}

  template<typename U> Observable &operator=(U value) {
    if (value != this->value_) {
      this->value_ = value;
    }
    return *this;
  }

  T const &operator*() const { return this->value_; }

  template<typename F> void subscribe(F &&) { log_observer_overflow(); }

  void notify() const {}

  uint8_t count() const { return 0; }

 private:
  T value_;
};

// A value read by the subscribers of another observable, which a change of it notifies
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

  T const &operator*() const { return this->value_; }

 private:
  T value_;
  const Source &observable_;
};

// Hands state to fn from the main loop. It replaces a call still pending for the same observable, so when the
// value changes more than once in one loop iteration only the last is delivered. One copy per type, not one
// in every place that sets a value
template<typename T> [[gnu::noinline]] void publish_deferred(const void *observable, void (*fn)(T), T state) {
  App.scheduler.set_timeout(observable, 0, [fn, state] { fn(state); });
}

// A value with one subscriber, a plain function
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
      publish_deferred(this, this->fn_, this->value_);
    }
  }

 private:
  T value_;
  void (*fn_)(T){nullptr};
};

// Nothing subscribes: keep only the value
template<typename T> class SingleObservable<T, false> : public Observable<T, 0> {
 public:
  using Observable<T, 0>::Observable;
  using Observable<T, 0>::operator=;
};

}  // namespace esphome::ratgdo
