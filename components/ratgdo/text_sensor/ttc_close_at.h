#pragma once

// "Auto close at" in ISO 8601 UTC for a timestamp text sensor; a numeric sensor's float32 would
// round epoch seconds to 128 s steps

#include <cstddef>
#include <cstdint>
#include <ctime>

namespace esphome::ratgdo {

// 2026-12-20T21:50:13Z is 20 characters; the stack buffer holds the widest each field's type allows
// (a 5 digit year, 3 digit fields), so GCC can prove the format never truncates
static constexpr size_t TTC_CLOSE_AT_TEXT_SIZE = 27;
// A broadcast this close to the time shown republishes nothing
static constexpr uint32_t TTC_CLOSE_AT_RESYNC_S = 2;
// The opener's count runs slow: a 5 minute countdown took 317 s (broadcasts 63 to 64 s apart)
static constexpr uint32_t TTC_COUNT_S_NUM = 127;  // 63.5 s
static constexpr uint32_t TTC_COUNT_S_DEN = 120;  // per 60 counts

// True when text has something to publish: the close time, or empty (unknown) when not counting.
// shown_epoch is the time shown, 0 for none
bool ttc_close_at_update(uint32_t &shown_epoch, uint16_t countdown, time_t now, char (&text)[TTC_CLOSE_AT_TEXT_SIZE]);

}  // namespace esphome::ratgdo
