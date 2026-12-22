#pragma once
// Stand-in for ESPHome's preferences on an ESP8266: saved words that survive reboot(), where each
// make_preference() takes the next ones. A record is the value's words and a check over them.
// With `searches`, load() and save() do as ESPHome 2027.1.0's esphome/core/preferences_rtc.h does
// (rtc_pref_load(), rtc_pref_save()); without, a load reads its own words only, as 2026.12.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <vector>

namespace esphome {

struct PreferencesStub {
    using Words = std::array<uint32_t, 64>;
    bool searches { false };
    bool setup_complete { false };
    Words words { };
    // The words before setup's first write over another record: a search reads these
    std::optional<Words> before_setup { };
    size_t next { 0 };
    int loads { 0 };

    void reboot()
    {
        this->setup_complete = false;
        this->before_setup.reset();
        this->next = 0;
        this->loads = 0;
    }
    static uint32_t check(const uint32_t* data, size_t size, uint32_t type)
    {
        for (size_t i = 0; i < size; i++) {
            type ^= (data[i] * 2654435769U) >> 1;
        }
        return type;
    }
    static bool valid(const Words& from, size_t at, size_t size, uint32_t type)
    {
        return from[at + size] == check(&from[at], size, type);
    }
    void copy_before_write()
    {
        if (this->searches && !this->setup_complete && !this->before_setup) {
            this->before_setup = this->words;
        }
    }
    void save(size_t own, uint32_t type, const std::vector<uint32_t>& data)
    {
        if (!valid(this->words, own, data.size(), type)) {
            this->copy_before_write();
        }
        std::copy(data.begin(), data.end(), &this->words[own]);
        this->words[own + data.size()] = check(data.data(), data.size(), type);
    }
    bool load(size_t own, uint32_t type, std::vector<uint32_t>& data)
    {
        const size_t size = data.size();
        this->loads++;
        if (valid(this->words, own, size, type)) {
            std::copy_n(&this->words[own], size, data.begin());
            return true;
        }
        const Words old = this->before_setup.value_or(this->words);
        for (size_t at = 0; this->searches && at + size < old.size(); at++) {
            if (at == own || !valid(old, at, size, type)) {
                continue;
            }
            // Moves the record here, and retires the old copy unless this one lies over its check
            this->copy_before_write();
            std::copy_n(&old[at], size + 1, &this->words[own]);
            std::copy_n(&old[at], size, data.begin());
            uint32_t& old_check = this->words[at + size];
            if ((at + size < own || at + size > own + size) && old_check == old[at + size]) {
                old_check = ~old_check;
            }
            return true;
        }
        return false;
    }
};
inline PreferencesStub preferences_stub;

class ESPPreferenceObject {
public:
    ESPPreferenceObject() = default;
    ESPPreferenceObject(size_t own, uint32_t type)
        : own_(own)
        , type_(type)
    {
    }
    // One no make_preference() gave saves and loads nothing
    template <typename T>
    bool save(const T* src)
    {
        if (!this->own_) {
            return false;
        }
        std::vector<uint32_t> data((sizeof(T) + 3) / 4);
        std::memcpy(data.data(), src, sizeof(T));
        preferences_stub.save(*this->own_, this->type_, data);
        return true;
    }
    template <typename T>
    bool load(T* dest)
    {
        std::vector<uint32_t> data((sizeof(T) + 3) / 4);
        if (!this->own_ || !preferences_stub.load(*this->own_, this->type_, data)) {
            return false;
        }
        std::memcpy(dest, data.data(), sizeof(T));
        return true;
    }

private:
    std::optional<size_t> own_ { };
    uint32_t type_ { 0 };
};

struct Preferences {
    template <typename T>
    ESPPreferenceObject make_preference(uint32_t type)
    {
        const size_t own = preferences_stub.next;
        preferences_stub.next += (sizeof(T) + 3) / 4 + 1;
        return { own, type };
    }
};
inline Preferences preferences;
inline Preferences* global_preferences = &preferences;

} // namespace esphome
