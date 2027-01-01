#pragma once
// Stand-in for ESPHome's preferences on an ESP8266: saved words that survive reboot(), where each
// make_preference() takes the next ones. What load() and save() do with them is ESPHome's own code.
#include "esphome/core/application.h"
#include "esphome/core/preferences_rtc.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>

namespace esphome {

struct PreferencesStub {
  using Words = std::array<uint32_t, 64>;
  Words words{};
  std::optional<Words> before_setup{};  // the copy a search reads once setup() has written over a value
  size_t next{0};

  void reboot() {
    App.setup_complete = false;
    this->before_setup.reset();
    this->next = 0;
  }
};
inline PreferencesStub preferences_stub;

// What preferences_rtc.h reads and writes, with offsets in bytes
struct PreferenceStore {
  static constexpr size_t STEP = 4;
  static constexpr size_t MAX_RECORD = 64;
  static uint8_t *bytes(PreferencesStub::Words &words) { return reinterpret_cast<uint8_t *>(words.data()); }

  size_t size() const { return sizeof(PreferencesStub::Words); }
  bool kept() const { return true; }
  bool read(size_t at, uint8_t *dest, size_t n) const {
    std::memcpy(dest, bytes(preferences_stub.words) + at, n);
    return true;
  }
  bool write(size_t at, const uint8_t *src, size_t n) const {
    std::memcpy(bytes(preferences_stub.words) + at, src, n);
    return true;
  }
  const uint8_t *snapshot(bool take) const {
    auto &copy = preferences_stub.before_setup;
    if (take && !copy) {
      copy = preferences_stub.words;
    }
    return copy ? bytes(*copy) : nullptr;
  }
};

class ESPPreferenceObject {
 public:
  ESPPreferenceObject() = default;
  ESPPreferenceObject(size_t own, uint32_t type) : own_(own), type_(type) {}
  // One no make_preference() gave saves and loads nothing
  template<typename T> bool save(const T *src) {
    return this->own_ && rtc_pref_save(PreferenceStore{}, *this->own_, this->type_, SIZE<T>,
                                       reinterpret_cast<const uint8_t *>(src), sizeof(T));
  }
  template<typename T> bool load(T *dest) {
    return this->own_ && rtc_pref_load(PreferenceStore{}, *this->own_, this->type_, SIZE<T>,
                                       reinterpret_cast<uint8_t *>(dest), sizeof(T));
  }

 private:
  template<typename T> static constexpr size_t SIZE = rtc_pref_padded<PreferenceStore>(sizeof(T));

  std::optional<size_t> own_{};  // in bytes
  uint32_t type_{0};
};

struct Preferences {
  template<typename T> ESPPreferenceObject make_preference(uint32_t type) {
    const size_t own = preferences_stub.next;
    preferences_stub.next += rtc_pref_bytes_to_words(sizeof(T)) + 1;
    return {own * 4, type};
  }
};
inline Preferences preferences;
inline Preferences *global_preferences = &preferences;

}  // namespace esphome
