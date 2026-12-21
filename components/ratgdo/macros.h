#pragma once

#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

#define PARENS ()

// Rescan macro tokens 256 times
#define EXPAND(...) EXPAND4(EXPAND4(EXPAND4(EXPAND4(__VA_ARGS__))))
#define EXPAND4(...) EXPAND3(EXPAND3(EXPAND3(EXPAND3(__VA_ARGS__))))
#define EXPAND3(...) EXPAND2(EXPAND2(EXPAND2(EXPAND2(__VA_ARGS__))))
#define EXPAND2(...) EXPAND1(EXPAND1(EXPAND1(EXPAND1(__VA_ARGS__))))
#define EXPAND1(...) __VA_ARGS__

#define FOR_EACH(macro, name, ...) \
    __VA_OPT__(EXPAND(FOR_EACH_HELPER(macro, name, __VA_ARGS__)))
#define FOR_EACH_HELPER(macro, name, a1, ...) \
    macro(name, a1)                           \
        __VA_OPT__(FOR_EACH_AGAIN PARENS(macro, name, __VA_ARGS__))
#define FOR_EACH_AGAIN() FOR_EACH_HELPER

#define ENUM_VARIANT0(name, val) name = val,
#define ENUM_VARIANT(name, tuple) ENUM_VARIANT0 tuple

#define TUPLE(x, y) x, y

#define LPAREN (

#define FROM_INT_CASE0(type, name, val) \
    case val:                           \
        return type::name;
#define FROM_INT_CASE(type, tuple) FROM_INT_CASE0 LPAREN type, TUPLE tuple)

// Only the case label, so every valid value falls through to one shared return
#define FROM_INT_LABEL0(type, name, val) case val:
#define FROM_INT_LABEL(type, tuple) FROM_INT_LABEL0 LPAREN type, TUPLE tuple)

// String blob helpers for packed enum-to-string lookup tables
#define STR_BLOB_ENTRY0(type, name, val) #name "\0"
#define STR_BLOB_ENTRY(type, tuple) STR_BLOB_ENTRY0 LPAREN type, TUPLE tuple)

#define VALUE_ENTRY0(type, name, val) val,
#define VALUE_ENTRY(type, tuple) VALUE_ENTRY0 LPAREN type, TUPLE tuple)

#define COUNT_ONE0(type, name, val) +1
#define COUNT_ONE(name, tuple) COUNT_ONE0 LPAREN name, TUPLE tuple)

// Platform-specific helpers for enum string return types
#ifdef USE_ESP8266
#define ENUM_STR_RET const esphome::LogString*
#define ENUM_STR_UNKNOWN LOG_STR("UNKNOWN")
#define ENUM_BLOB_ATTR PROGMEM
#define ENUM_STR_CAST(str) reinterpret_cast<const esphome::LogString*>(str)
#else
#define ENUM_STR_RET const char*
#define ENUM_STR_UNKNOWN "UNKNOWN"
#define ENUM_BLOB_ATTR
#define ENUM_STR_CAST(str) (str)
#endif

namespace esphome::ratgdo {
namespace detail {

    // Whether the last of the packed names (each ends in a NUL, then the literal's own) is UNKNOWN
    template <size_t N>
    constexpr bool last_name_is_unknown(const char (&names)[N])
    {
        constexpr char unknown[] = "UNKNOWN";
        constexpr size_t len = sizeof(unknown) - 1;
        if (N < len + 2 || (N > len + 2 && names[N - len - 3] != '\0')) {
            return false;
        }
        for (size_t i = 0; i < len; ++i) {
            if (names[N - len - 2 + i] != unknown[i]) {
                return false;
            }
        }
        return true;
    }

    // Whether values run 0, 1, 2, ... so each one is its own index into names; a larger last value
    // must be the UNKNOWN sentinel (as PairedDevice::UNKNOWN = 0xff); it logs UNKNOWN
    template <size_t N>
    constexpr bool enum_is_dense(std::initializer_list<int> values, const char (&names)[N])
    {
        int index = 0;
        const int last = static_cast<int>(values.size()) - 1;
        for (int value : values) {
            if (value != index && !(index == last && value > last && last_name_is_unknown(names))) {
                return false;
            }
            ++index;
        }
        return true;
    }

    // Name index of names, which holds count names, or UNKNOWN if index is past the end. Out of
    // line, so every ENUM and ENUM_SPARSE shares one copy of the walk.
    __attribute__((noinline)) inline ENUM_STR_RET enum_string(const char* names, uint8_t count, uint8_t index)
    {
        if (index >= count) {
            return ENUM_STR_UNKNOWN;
        }
        return ENUM_STR_CAST(::esphome::progmem_skip_strings(names, index));
    }

    // The name of value, found by its index in values, which holds one value for each of the count
    // names, or UNKNOWN if value is not listed
    __attribute__((noinline)) inline ENUM_STR_RET sparse_enum_string(
        const uint16_t* values, uint8_t count, const char* names, uint16_t value)
    {
        uint8_t i = 0;
        while (i < count && ::esphome::progmem_read_uint16(&values[i]) != value) {
            ++i;
        }
        return enum_string(names, count, i);
    }

} // namespace detail
} // namespace esphome::ratgdo

// ENUM: packed string blob, walked to the name at the value (for contiguous 0-based enums with uint8_t type)
#define ENUM(name, type, ...)                                                                            \
    enum class name : type {                                                                             \
        FOR_EACH(ENUM_VARIANT, name, __VA_ARGS__)                                                        \
    };                                                                                                   \
    static_assert(sizeof(type) == 1, "ENUM() requires uint8_t type; use ENUM_SPARSE() for wider types"); \
    static_assert(::esphome::ratgdo::detail::enum_is_dense(                                              \
                      { FOR_EACH(VALUE_ENTRY, name, __VA_ARGS__) },                                      \
                      FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__)),                                      \
        #name ": ENUM() values must run 0, 1, 2, ... (or a last UNKNOWN); use ENUM_SPARSE()");           \
    inline ENUM_STR_RET                                                                                  \
    name##_to_string(name _e)                                                                            \
    {                                                                                                    \
        static constexpr size_t _n = (0 FOR_EACH(COUNT_ONE, name, __VA_ARGS__));                         \
        static_assert(_n <= 255, "ENUM() supports at most 255 values");                                  \
        static const char _b[] ENUM_BLOB_ATTR = FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__);             \
        return ::esphome::ratgdo::detail::enum_string(_b, _n, static_cast<uint8_t>(_e));                 \
    }                                                                                                    \
    inline name                                                                                          \
    to_##name(type _t, name _unknown)                                                                    \
    {                                                                                                    \
        switch (_t) {                                                                                    \
            FOR_EACH(FROM_INT_CASE, name, __VA_ARGS__)                                                   \
        default:                                                                                         \
            return _unknown;                                                                             \
        }                                                                                                \
    }

// ENUM_SPARSE: for non-contiguous enum values. _to_string() scans a value table for the index into
// a packed string blob, both in flash, which costs less than an if-chain or a switch (CSWTCH);
// the table is uint16_t for every enum so all of them share one sparse_enum_string();
// to_<name>() lists every value as a grouped case label falling through to one return
#define ENUM_SPARSE(name, type, ...)                                                                 \
    enum class name : type {                                                                         \
        FOR_EACH(ENUM_VARIANT, name, __VA_ARGS__)                                                    \
    };                                                                                               \
    inline ENUM_STR_RET                                                                              \
    name##_to_string(name _e)                                                                        \
    {                                                                                                \
        static constexpr size_t _n = (0 FOR_EACH(COUNT_ONE, name, __VA_ARGS__));                     \
        static_assert(_n <= 255, "ENUM_SPARSE() supports at most 255 values");                       \
        static_assert(sizeof(type) <= 2, "ENUM_SPARSE() supports at most 16 bit values");            \
        static const uint16_t _v[_n] ENUM_BLOB_ATTR = { FOR_EACH(VALUE_ENTRY, name, __VA_ARGS__) };  \
        static const char _b[] ENUM_BLOB_ATTR = FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__);         \
        return ::esphome::ratgdo::detail::sparse_enum_string(_v, _n, _b, static_cast<uint16_t>(_e)); \
    }                                                                                                \
    inline name                                                                                      \
    to_##name(type _t, name _unknown)                                                                \
    {                                                                                                \
        switch (_t) {                                                                                \
            FOR_EACH(FROM_INT_LABEL, name, __VA_ARGS__)                                              \
            return static_cast<name>(_t);                                                            \
        default:                                                                                     \
            return _unknown;                                                                         \
        }                                                                                            \
    }

#define SUM_TYPE_UNION_MEMBER0(type, var) type var;
#define SUM_TYPE_UNION_MEMBER(name, tuple) SUM_TYPE_UNION_MEMBER0 tuple

#define SUM_TYPE_ENUM_MEMBER0(type, var) var,
#define SUM_TYPE_ENUM_MEMBER(name, tuple) SUM_TYPE_ENUM_MEMBER0 tuple

#define SUM_TYPE_CONSTRUCTOR0(name, type, val) \
    name(type&& arg)                           \
        : tag(Tag::val)                        \
    {                                          \
        value.val = std::move(arg);            \
    }
#define SUM_TYPE_CONSTRUCTOR(name, tuple) SUM_TYPE_CONSTRUCTOR0 LPAREN name, TUPLE tuple)

#define SUM_TYPE(name, ...)                                    \
    class name {                                               \
    public:                                                    \
        union {                                                \
            FOR_EACH(SUM_TYPE_UNION_MEMBER, name, __VA_ARGS__) \
        } value;                                               \
        enum class Tag {                                       \
            void_,                                             \
            FOR_EACH(SUM_TYPE_ENUM_MEMBER, name, __VA_ARGS__)  \
        } tag;                                                 \
                                                               \
        name()                                                 \
            : tag(Tag::void_)                                  \
        {                                                      \
        }                                                      \
        FOR_EACH(SUM_TYPE_CONSTRUCTOR, name, __VA_ARGS__)      \
    };
