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
#include "esphome/core/progmem.h"
#include "macros.h"
#include <cstddef>
#include <cstdint>
#include <ctime>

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
// Auto close is off: Disabled, or Init (disabled) after an opener reboot
inline constexpr bool ttc_is_disabled(TtcState state)
{
    return state == TtcState::TTC_DISABLED || state == TtcState::TTC_INITIALIZING_DISABLED;
}
// A countdown the hub shows: any while Counting, and a nonzero one while Ready or Holding. The
// opener sends its first countdown about 0.2 s before it reports Counting, and it does not count
// while holding, so there the hold has ended
inline constexpr bool ttc_countdown_shown(TtcState state, uint16_t seconds)
{
    return state == TtcState::TTC_ENABLED_COUNTING
        || (seconds != 0 && (state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_HOLDING));
}

// The auto close times the "Auto close time" select offers, in its option order (the options in
// select/__init__.py; TTC_LIMIT_OPTION_MINUTES in ratgdo_state.cpp). The first is Off, which
// disables TTC. These are the only limits ratgdo sends
static constexpr uint8_t TTC_LIMIT_OPTION_COUNT = 9;
// The select's last option, "Other": shown for a limit set elsewhere (a wall control) that is
// none of the times, so the select never shows a time the opener does not have. Picking it sends
// nothing
static constexpr uint8_t TTC_LIMIT_OPTION_OTHER = TTC_LIMIT_OPTION_COUNT;
// ttc_limit_option_shown(): nothing to show yet
static constexpr uint8_t TTC_LIMIT_OPTION_NONE = TTC_LIMIT_OPTION_OTHER + 1;
// An option's seconds; TTC_SECONDS_UNKNOWN past the last
uint16_t ttc_limit_option_seconds(size_t index);
// Whether these seconds are one of the options
bool ttc_limit_is_option(uint16_t seconds);
// The option the select shows: Off whenever TTC is disabled (either disabled state; the opener can
// keep a limit while disabled) or the limit is 0, the time that is exactly the limit, otherwise
// TTC_LIMIT_OPTION_OTHER. TTC_LIMIT_OPTION_NONE (nothing shown) until both the state and the limit
// are known, unless the state is disabled
size_t ttc_limit_option_shown(TtcState state, uint16_t seconds);

// The "Auto close at" text sensor's value: when the opener will close, as its countdown and the
// clock give it, in ISO 8601 UTC ("2026-12-20T21:45:13+00:00"), which Home Assistant shows as a
// time (device_class timestamp). A numeric sensor would not do: it is a float32 on the API, about
// 128 s steps for epoch seconds
class TtcCloseAt {
public:
    // The text and its terminator
    static constexpr size_t TEXT_SIZE = 26;
    // A countdown broadcast this close to the time shown moves nothing (the opener sends one about
    // every 63 s, and the seconds it reports are rounded)
    static constexpr uint32_t RESYNC_S = 2;
    // The opener's countdown runs slow: 60 counts take about 63.5 s. Measured on a Sec+2 opener's
    // 5 minute countdown, broadcasts 300, 240 ... 0 came 63 to 64 s apart, 317 s in all; a 1 minute
    // one took 63 s. The close time scales the count by this, so the first value is right and the
    // broadcasts after it stay within RESYNC_S: seconds = counts * COUNT_S_NUM / COUNT_S_DEN
    static constexpr uint32_t COUNT_S_NUM = 127; // 63.5 s
    static constexpr uint32_t COUNT_S_DEN = 120; // per 60 counts
    // A countdown (TTC_SECONDS_UNKNOWN when not counting) at clock now (the system clock, which a
    // time component sets; before that it reads 1970). True when text has something to publish:
    // the close time, or an empty text for unknown, which Home Assistant shows as unknown
    bool update(uint16_t countdown, time_t now, char (&text)[TEXT_SIZE]);

protected:
    uint32_t epoch_ { 0 }; // the time shown; 0 for none
};

// Obstruction sensor checks (obstruction_loop(), and the dry contact beam break check)
static constexpr uint32_t OBSTRUCTION_CHECK_PERIOD = 50; // ms
static constexpr uint32_t OBSTRUCTION_PULSES_LOWER_LIMIT = 3; // pulses in a check for an awake sensor
static constexpr uint32_t ASLEEP_SETTLE_MS = 700; // after the sensor last read asleep, before an obstruction is reported

} // namespace esphome::ratgdo
