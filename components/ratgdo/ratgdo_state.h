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
#include "macros.h"
#include <cstdint>

namespace esphome::ratgdo {

ENUM(DoorState, uint8_t,
    (UNKNOWN, 0),
    (OPEN, 1),
    (CLOSED, 2),
    (STOPPED, 3),
    (OPENING, 4),
    (CLOSING, 5))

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

struct TtcLimit {
    uint16_t seconds;
};

struct TtcCountdown {
    uint16_t seconds;
};

// The byte1 of a Security+ 2.0 TTC_STATE message. Prefixed with TTC_
// because plain names like DISABLED and UNKNOWN collide with #define
// macros in vendored Arduino core headers, and the preprocessor ignores
// enum class scoping. A wall control acknowledges a broadcast with 0x01,
// which is not a state and decodes as TTC_UNKNOWN.
ENUM_SPARSE(TtcState, uint8_t,
    (TTC_UNKNOWN, 0x00),
    (TTC_ENABLED_COUNTING, 0x02),
    (TTC_DISABLED, 0x09), // the limit is 0
    (TTC_ENABLED_HOLDING, 0x0a),
    (TTC_CLOSING_ALERT, 0x0b), // countdown ended; the lights flash and it beeps for about 8s before closing
    (TTC_ENABLED_READY, 0x0c), // enabled, not counting
    (TTC_INITIALIZING_ENABLED, 0x0d), // after an opener reboot, until the door opens
    (TTC_INITIALIZING_DISABLED, 0x0e))

// True when TTC is enabled but not currently active: the door isn't open,
// no broadcast has been seen yet this cycle, or the watchdog assumed comms
// failure and gave up.
inline constexpr bool ttc_is_ready(TtcState state)
{
    return state == TtcState::TTC_ENABLED_READY;
}

// True when counting down
inline constexpr bool ttc_is_counting(TtcState state)
{
    return state == TtcState::TTC_ENABLED_COUNTING;
}

// True when the door is holding open (and the countdown can be restarted).
inline constexpr bool ttc_is_holding(TtcState state)
{
    return state == TtcState::TTC_ENABLED_HOLDING;
}

// True when TTC is in one of the ENABLED_* states (ready, counting, or
// holding) - i.e. the GDO has confirmed a real, actionable state.
inline constexpr bool ttc_is_enabled(TtcState state)
{
    return ttc_is_ready(state) || ttc_is_counting(state) || ttc_is_holding(state);
}

// True when the GDO hasn't confirmed a real TTC state yet; it drops a
// TTC_ACTION sent in this state.
inline constexpr bool ttc_is_initializing(TtcState state)
{
    return state == TtcState::TTC_INITIALIZING_ENABLED || state == TtcState::TTC_INITIALIZING_DISABLED;
}

} // namespace esphome::ratgdo
