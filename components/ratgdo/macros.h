#pragma once

#include <cstddef>
#include <cstdint>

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

namespace esphome::ratgdo {
namespace detail {

    template <size_t N>
    struct EnumStringOffsets {
        uint8_t data[N];
    };

    template <size_t Count, size_t BlobSize>
    constexpr EnumStringOffsets<Count> compute_enum_string_offsets(const char (&blob)[BlobSize])
    {
        EnumStringOffsets<Count> result { };
        result.data[0] = 0;
        size_t entry = 1;
        for (size_t i = 0; i < BlobSize - 1 && entry < Count; ++i) {
            if (blob[i] == '\0') {
                result.data[entry++] = static_cast<uint8_t>(i + 1);
            }
        }
        return result;
    }

    // The name of value in names, which holds one name for each of the count values, or nullptr if
    // value is not listed. Out of line, so every ENUM_SPARSE shares one copy of the scan.
    __attribute__((noinline)) inline const char* sparse_enum_string(
        const uint16_t* values, uint8_t count, const char* names, uint16_t value)
    {
        for (uint8_t i = 0; i < count; ++i) {
            if (::esphome::progmem_read_uint16(&values[i]) == value) {
                return ::esphome::progmem_skip_strings(names, i);
            }
        }
        return nullptr;
    }

} // namespace detail
} // namespace esphome::ratgdo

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

// ENUM: packed string blob with O(1) offset lookup (for contiguous 0-based enums with uint8_t type)
#define ENUM(name, type, ...)                                                                                 \
    enum class name : type {                                                                                  \
        FOR_EACH(ENUM_VARIANT, name, __VA_ARGS__)                                                             \
    };                                                                                                        \
    static_assert(sizeof(type) == 1, "ENUM() requires uint8_t type; use ENUM_SPARSE() for wider types");      \
    inline ENUM_STR_RET                                                                                       \
    name##_to_string(name _e)                                                                                 \
    {                                                                                                         \
        static constexpr size_t _n = (0 FOR_EACH(COUNT_ONE, name, __VA_ARGS__));                              \
        static const char _b[] ENUM_BLOB_ATTR = FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__);                  \
        static_assert(sizeof(_b) <= 256, "ENUM() string blob exceeds 255 bytes; use shorter names");          \
        static constexpr auto _o ENUM_BLOB_ATTR = ::esphome::ratgdo::detail::compute_enum_string_offsets<_n>( \
            FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__));                                                     \
        auto _i = static_cast<uint8_t>(_e);                                                                   \
        if (_i >= _n)                                                                                         \
            return ENUM_STR_UNKNOWN;                                                                          \
        return ENUM_STR_CAST(&_b[::esphome::progmem_read_byte(&_o.data[_i])]);                                \
    }                                                                                                         \
    inline name                                                                                               \
    to_##name(type _t, name _unknown)                                                                         \
    {                                                                                                         \
        switch (_t) {                                                                                         \
            FOR_EACH(FROM_INT_CASE, name, __VA_ARGS__)                                                        \
        default:                                                                                              \
            return _unknown;                                                                                  \
        }                                                                                                     \
    }

// ENUM_SPARSE: for non-contiguous enum values. _to_string() scans a value table for the index into
// a packed string blob, both in flash, which costs less than an if-chain or a switch (CSWTCH);
// the table is uint16_t for every enum so all of them share one sparse_enum_string();
// to_<name>() lists every value as a grouped case label falling through to one return
#define ENUM_SPARSE(name, type, ...)                                                                \
    enum class name : type {                                                                        \
        FOR_EACH(ENUM_VARIANT, name, __VA_ARGS__)                                                   \
    };                                                                                              \
    inline ENUM_STR_RET                                                                             \
    name##_to_string(name _e)                                                                       \
    {                                                                                               \
        static constexpr size_t _n = (0 FOR_EACH(COUNT_ONE, name, __VA_ARGS__));                    \
        static_assert(_n <= 255, "ENUM_SPARSE() supports at most 255 values");                      \
        static_assert(sizeof(type) <= 2, "ENUM_SPARSE() supports at most 16 bit values");           \
        static const uint16_t _v[_n] ENUM_BLOB_ATTR = { FOR_EACH(VALUE_ENTRY, name, __VA_ARGS__) }; \
        static const char _b[] ENUM_BLOB_ATTR = FOR_EACH(STR_BLOB_ENTRY, name, __VA_ARGS__);        \
        const char* _s = ::esphome::ratgdo::detail::sparse_enum_string(                             \
            _v, _n, _b, static_cast<uint16_t>(_e));                                                 \
        if (_s == nullptr)                                                                          \
            return ENUM_STR_UNKNOWN;                                                                \
        return ENUM_STR_CAST(_s);                                                                   \
    }                                                                                               \
    inline name                                                                                     \
    to_##name(type _t, name _unknown)                                                               \
    {                                                                                               \
        switch (_t) {                                                                               \
            FOR_EACH(FROM_INT_LABEL, name, __VA_ARGS__)                                             \
            return static_cast<name>(_t);                                                           \
        default:                                                                                    \
            return _unknown;                                                                        \
        }                                                                                           \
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
