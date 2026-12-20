/************************************
 * Rage
 * Against
 * The
 * Garage
 * Door
 * Opener
 *
 * Copyright (C) 2022  Paul Wieland
 *
 * GNU GENERAL PUBLIC LICENSE
 ************************************/

#pragma once
#include "esphome/core/defines.h"
#include "esphome/core/hal.h"
#include "esphome/core/progmem.h"
#include "macros.h"
#include <cstddef>
#include <cstdint>
#include <cstdlib>

namespace esphome::ratgdo {

ENUM(DoorState, uint8_t,
    (UNKNOWN, 0),
    (OPEN, 1),
    (CLOSED, 2),
    (STOPPED, 3),
    (OPENING, 4),
    (CLOSING, 5))
// A door at an end or on its way there
inline bool opening_or_open(DoorState state) { return state == DoorState::OPENING || state == DoorState::OPEN; }
inline bool closing_or_closed(DoorState state) { return state == DoorState::CLOSING || state == DoorState::CLOSED; }

ENUM(DoorActionDelayed, uint8_t,
    (NO, 0),
    (YES, 1))

/// Enum for all states a the light can be in.
ENUM(LightState, uint8_t,
    (OFF, 0),
    (ON, 1),
    (UNKNOWN, 2))
LightState light_state_toggle(LightState state);

/// Enum for all states a the lock can be in.
ENUM(LockState, uint8_t,
    (UNLOCKED, 0),
    (LOCKED, 1),
    (UNKNOWN, 2))
LockState lock_state_toggle(LockState state);

/// MotionState for all states a the motion can be in.
ENUM(MotionState, uint8_t,
    (CLEAR, 0),
    (DETECTED, 1),
    (UNKNOWN, 2))

/// Enum for all states a the obstruction can be in.
ENUM(ObstructionState, uint8_t,
    (OBSTRUCTED, 0),
    (CLEAR, 1),
    (UNKNOWN, 2))

/// Enum for all states a the motor can be in.
ENUM(MotorState, uint8_t,
    (OFF, 0),
    (ON, 1),
    (UNKNOWN, 2))

ENUM(ManuallyOperatedState, uint8_t,
    (NO, 0),
    (YES, 1))

/// Enum for all states the button can be in.
ENUM(ButtonState, uint8_t,
    (PRESSED, 0),
    (RELEASED, 1),
    (UNKNOWN, 2))

ENUM_SPARSE(BatteryState, uint8_t,
    (UNKNOWN, 0),
    (CHARGING, 0x6),
    (FULL, 0x8))

/// Enum for learn states.
ENUM(LearnState, uint8_t,
    (INACTIVE, 0),
    (ACTIVE, 1),
    (UNKNOWN, 2))
LearnState learn_state_toggle(LearnState state);

ENUM(PairedDevice, uint8_t,
    (ALL, 0),
    (REMOTE, 1),
    (KEYPAD, 2),
    (WALL_CONTROL, 3),
    (ACCESSORY, 4),
    (UNKNOWN, 0xff))

// actions
ENUM(LightAction, uint8_t,
    (OFF, 0),
    (ON, 1),
    (TOGGLE, 2),
    (UNKNOWN, 3))

ENUM(LockAction, uint8_t,
    (UNLOCK, 0),
    (LOCK, 1),
    (TOGGLE, 2),
    (UNKNOWN, 3))

ENUM(DoorAction, uint8_t,
    (CLOSE, 0),
    (OPEN, 1),
    (TOGGLE, 2),
    (STOP, 3),
    (UNKNOWN, 4))

#ifdef RATGDO_USE_VEHICLE_SENSORS
ENUM(VehicleDetectedState, uint8_t,
    (NO, 0),
    (YES, 1))

ENUM(VehicleArrivingState, uint8_t,
    (NO, 0),
    (YES, 1))

ENUM(VehicleLeavingState, uint8_t,
    (NO, 0),
    (YES, 1))
#endif

struct Openings {
    uint16_t count;
    uint8_t flag;
};

struct PairedDeviceCount {
    PairedDevice kind;
    uint8_t count;
};

// A Security+ 2.0 TTC limit or countdown in seconds; TTC_SECONDS_UNKNOWN until the opener reports one
static constexpr uint16_t TTC_SECONDS_UNKNOWN = 0xffff;
struct TtcLimit {
    uint16_t seconds;
};
struct TtcCountdown {
    uint16_t seconds;
};

// The auto close times the "Auto close time" select offers, in minutes, in its option order (the
// options in select/__init__.py). 0 is Off, which disables TTC. The only limits ratgdo sends
static constexpr uint8_t TTC_LIMIT_OPTION_COUNT = 9;
static const uint8_t TTC_LIMIT_OPTION_MINUTES[TTC_LIMIT_OPTION_COUNT] PROGMEM = { 0, 1, 5, 10, 15, 20, 30, 60, 90 };
// An option's seconds; TTC_SECONDS_UNKNOWN past the last
inline uint16_t ttc_limit_option_seconds(size_t index)
{
    return index < TTC_LIMIT_OPTION_COUNT ? static_cast<uint16_t>(progmem_read_byte(&TTC_LIMIT_OPTION_MINUTES[index]) * 60)
                                          : TTC_SECONDS_UNKNOWN;
}
// The option of exactly these seconds, or TTC_LIMIT_OPTION_COUNT for none: what a set accepts
inline size_t ttc_limit_option_exact(uint16_t seconds)
{
    size_t i = 0;
    while (i < TTC_LIMIT_OPTION_COUNT && ttc_limit_option_seconds(i) != seconds) {
        i++;
    }
    return i;
}
// The option the select shows for a limit the opener reports: Off for 0, otherwise the nearest
// time (the shorter on a tie), so a custom limit set at a wall control shows close to what it is.
// TTC_LIMIT_OPTION_COUNT while the limit is unknown
inline size_t ttc_limit_option_nearest(uint16_t seconds)
{
    if (seconds == TTC_SECONDS_UNKNOWN) {
        return TTC_LIMIT_OPTION_COUNT;
    }
    if (seconds == 0) {
        return 0;
    }
    size_t best = 1;
    for (size_t i = 2; i < TTC_LIMIT_OPTION_COUNT; i++) {
        const int32_t d = std::abs(static_cast<int32_t>(ttc_limit_option_seconds(i)) - seconds);
        const int32_t best_d = std::abs(static_cast<int32_t>(ttc_limit_option_seconds(best)) - seconds);
        if (d < best_d) { // a tie keeps the shorter, found first
            best = i;
        }
    }
    return best;
}

// The byte1 of a Security+ 2.0 TTC_STATE message. Prefixed with TTC_
// because plain names like DISABLED and UNKNOWN collide with #define
// macros in vendored Arduino core headers, and the preprocessor ignores
// enum class scoping. Logged and published by TtcStateLabels below. A
// wall control acknowledges a broadcast with 0x01, which is not a state:
// to_TtcState() gives the default for it, as for any value not listed.
ENUM_SPARSE(TtcState, uint8_t,
    (TTC_UNKNOWN, 0x00),
    (TTC_ENABLED_COUNTING, 0x02),
    (TTC_DISABLED, 0x09), // the limit is 0
    (TTC_ENABLED_HOLDING, 0x0a),
    (TTC_CLOSING_ALERT, 0x0b), // countdown ended; the lights flash and it beeps for about 8s before closing
    (TTC_ENABLED_READY, 0x0c), // enabled, not counting
    (TTC_INITIALIZING_ENABLED, 0x0d), // after an opener reboot, until the door opens
    (TTC_INITIALIZING_DISABLED, 0x0e))

// User-facing labels, indexed by the TtcState value, for the text sensor and the logs. The values
// the opener never sends are empty.
PROGMEM_STRING_TABLE(TtcStateLabels, "Unknown", "", "Counting", "", "", "", "", "", "", "Disabled", "Holding",
    "Closing alert", "Ready", "Init (enabled)", "Init (disabled)");
static_assert(TtcStateLabels::COUNT == static_cast<uint8_t>(TtcState::TTC_INITIALIZING_DISABLED) + 1,
    "one label for each TtcState value up to the last");

// The hold switch is on in this state only
inline constexpr bool ttc_is_holding(TtcState state) { return state == TtcState::TTC_ENABLED_HOLDING; }

// The option the auto close time select shows: Off whenever TTC is Disabled (the opener can keep a
// limit while disabled), otherwise the one nearest the limit; TTC_LIMIT_OPTION_COUNT for none
inline size_t ttc_limit_option_shown(TtcState state, uint16_t seconds)
{
    return state == TtcState::TTC_DISABLED ? 0 : ttc_limit_option_nearest(seconds);
}

} // namespace esphome::ratgdo
