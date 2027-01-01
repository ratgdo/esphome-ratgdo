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
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome::ratgdo {

// door_position and door_start_position before anything is known
constexpr float DOOR_POSITION_UNKNOWN = -1.0f;

ENUM(DoorState, uint8_t, (UNKNOWN, 0), (OPEN, 1), (CLOSED, 2), (STOPPED, 3), (OPENING, 4), (CLOSING, 5))
// A door at an end or on its way there
inline bool opening_or_open(DoorState state) { return state == DoorState::OPENING || state == DoorState::OPEN; }
inline bool closing_or_closed(DoorState state) { return state == DoorState::CLOSING || state == DoorState::CLOSED; }
// UNKNOWN is neither
inline bool state_moving(DoorState state) { return state == DoorState::OPENING || state == DoorState::CLOSING; }
inline bool state_at_end(DoorState state) { return state == DoorState::OPEN || state == DoorState::CLOSED; }
// Written out, not with state_at_end(): the compiler then makes it one range check, inline
inline bool state_at_rest(DoorState state) {
  return state == DoorState::OPEN || state == DoorState::CLOSED || state == DoorState::STOPPED;
}
// Where a move ends and the way it goes: opening if opens, else closing
inline constexpr DoorState end_for(bool opens) { return opens ? DoorState::OPEN : DoorState::CLOSED; }
inline constexpr DoorState way_for(bool opens) { return opens ? DoorState::OPENING : DoorState::CLOSING; }
// The way a door leaves an end
inline constexpr DoorState way_from(DoorState end) { return way_for(end != DoorState::OPEN); }

ENUM(DoorActionDelayed, uint8_t, (NO, 0), (YES, 1))

ENUM(LightState, uint8_t, (OFF, 0), (ON, 1), (UNKNOWN, 2))
inline constexpr LightState light_for(bool on) { return on ? LightState::ON : LightState::OFF; }

ENUM(LockState, uint8_t, (UNLOCKED, 0), (LOCKED, 1), (UNKNOWN, 2))
inline constexpr LockState lock_for(bool locked) { return locked ? LockState::LOCKED : LockState::UNLOCKED; }

ENUM(MotionState, uint8_t, (CLEAR, 0), (DETECTED, 1), (UNKNOWN, 2))

ENUM(ObstructionState, uint8_t, (OBSTRUCTED, 0), (CLEAR, 1), (UNKNOWN, 2))
inline constexpr ObstructionState obstruction_for(bool obstructed) {
  return obstructed ? ObstructionState::OBSTRUCTED : ObstructionState::CLEAR;
}

ENUM(MotorState, uint8_t, (OFF, 0), (ON, 1), (UNKNOWN, 2))

ENUM(ManuallyOperatedState, uint8_t, (NO, 0), (YES, 1))

/// Whether the opener refused a close since the door last closed.
ENUM(CloseRefusedState, uint8_t, (NO, 0), (YES, 1))

ENUM(ButtonState, uint8_t, (PRESSED, 0), (RELEASED, 1), (UNKNOWN, 2))

ENUM_SPARSE(BatteryState, uint8_t, (UNKNOWN, 0),
            (NO_BATTERY, 0x1),         // none fitted, or dead: the wall control shows no battery
            (BATTERY_CONNECTED, 0x2),  // as one is connected, about 18 s before CHARGE_STARTED
            (LOW_BATTERY, 0x3),        // on battery and running down; a worn out battery gets here in 2 s
            (ON_BATTERY, 0x4),
            (POWER_LOST, 0x5),  // as the power goes out, about 2 s before the battery's state; shown as ON_BATTERY
            (CHARGING, 0x6),
            (CHARGE_STARTED, 0x7),  // a battery was found, after a restart or once connected; shown as CHARGING
            (FULL, 0x8))

// User-facing labels, indexed by the BatteryState value, for the text sensor and the logs. The values
// battery_received_() replaces are empty.
PROGMEM_STRING_TABLE(BatteryStateLabels, "Unknown", "No battery", "Battery connected", "Low battery", "On battery", "",
                     "Charging", "", "Full");
static_assert(BatteryStateLabels::COUNT == static_cast<uint8_t>(BatteryState::FULL) + 1,
              "one label for each BatteryState value up to the last");

ENUM(LearnState, uint8_t, (INACTIVE, 0), (ACTIVE, 1), (UNKNOWN, 2))

ENUM(PairedDevice, uint8_t, (ALL, 0), (REMOTE, 1), (KEYPAD, 2), (WALL_CONTROL, 3), (ACCESSORY, 4), (UNKNOWN, 0xff))

ENUM(LightAction, uint8_t, (OFF, 0), (ON, 1), (TOGGLE, 2), (UNKNOWN, 3))

ENUM(DoorAction, uint8_t, (CLOSE, 0), (OPEN, 1), (TOGGLE, 2), (STOP, 3), (UNKNOWN, 4))
// The action that opens or closes the door
inline constexpr DoorAction action_for(bool opens) { return opens ? DoorAction::OPEN : DoorAction::CLOSE; }

// What a press of the one button does while the door closes, as set by the user (dry contact without an encoder):
// openers differ, and limit switches do not show it. The order is that of the select's options (select/__init__.py)
enum class PressWhileClosing : uint8_t { NOT_SET, STOPS, REVERSES };

// What DoorControl waits for after it sent a STOP. A STOP is only answered when the door reports
// its next state (on encoder builds, when the stopped watchdog fires); until then:
//   STOP      another Stop is dropped: on single-button openers a second pulse restarts the door
//   OPEN      door_open() once the door is at rest (Open while a STOP is on its way, or one whose own
//             press stops the door: dry contact)
//   CLOSE     door_close() once the door is at rest (Close while opening, or while closing behind
//             a STOP or a position move), with its TOGGLE fallback when no obstruction sensor is
//             detected
//   POSITION  move to door_pending_position_ once the door is at rest
//   RETRY_OPEN, RETRY_CLOSE  a wrong-direction correction: the plain action, sent once, with no
//             intent so a second wrong-way start is not corrected again
//   RETRY_POSITION  the correction of a move to a position: the move again, sent once, so that it ends
//             at its target
// Any other command replaces it. A STOP that the door never answers expires; on dry contact
// encoder builds the others wait for the stopped watchdog, which always ends a move.
// Each command is next to its retry: door_at_rest_() is smaller for it
enum class DoorPending : uint8_t {
  NONE,
  STOP,
  OPEN,
  RETRY_OPEN,
  CLOSE,
  RETRY_CLOSE,
  POSITION,
  RETRY_POSITION,
};

// Whether a command waits behind the STOP
inline constexpr bool command_waits(DoorPending pending) {
  return pending != DoorPending::NONE && pending != DoorPending::STOP;
}

#ifdef RATGDO_USE_VEHICLE_SENSORS
ENUM(VehicleDetectedState, uint8_t, (NO, 0), (YES, 1))

ENUM(VehicleArrivingState, uint8_t, (NO, 0), (YES, 1))

ENUM(VehicleLeavingState, uint8_t, (NO, 0), (YES, 1))
#endif

// How often the door has been opened, as the opener counts it
struct Openings {
  uint16_t count;
};

// A paired device count until the opener reports one
const uint8_t PAIRED_DEVICES_UNKNOWN = 0xFF;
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
// clang-format off: one value per line
ENUM_SPARSE(TtcState, uint8_t,
  (TTC_UNKNOWN, 0x00),
  (TTC_ENABLED_COUNTING, 0x02),
  (TTC_DISABLED, 0x09),  // the limit is 0
  (TTC_ENABLED_HOLDING, 0x0a),
  (TTC_CLOSING_ALERT, 0x0b),  // countdown ended; the lights flash and it beeps for about 8s before closing
  (TTC_ENABLED_READY, 0x0c),  // enabled, not counting
  // Enabled, but it cannot run: after an opener reboot until the door opens, once the beam has been blocked for
  // about 4 s, at a power cut. The next is the same with it disabled
  (TTC_INITIALIZING_ENABLED, 0x0d),
  (TTC_INITIALIZING_DISABLED, 0x0e))
// clang-format on

// User-facing labels, indexed by the TtcState value, for the text sensor and the logs. The values
// the opener never sends are empty.
PROGMEM_STRING_TABLE(TtcStateLabels, "Unknown", "", "Counting", "", "", "", "", "", "", "Disabled", "Holding",
                     "Closing alert", "Ready", "Init (enabled)", "Init (disabled)");
static_assert(TtcStateLabels::COUNT == static_cast<uint8_t>(TtcState::TTC_INITIALIZING_DISABLED) + 1,
              "one label for each TtcState value up to the last");

inline const LogString *ttc_state_log_str(TtcState state) {
  return TtcStateLabels::get_log_str(state, TtcState::TTC_UNKNOWN);
}
// The hold switch is on in this state only
inline constexpr bool ttc_is_holding(TtcState state) { return state == TtcState::TTC_ENABLED_HOLDING; }
// Auto close is off: Disabled or Init (disabled)
inline constexpr bool ttc_is_disabled(TtcState state) {
  return state == TtcState::TTC_DISABLED || state == TtcState::TTC_INITIALIZING_DISABLED;
}
// Auto close can run: a hold or a release acts in these states only
inline constexpr bool ttc_is_active(TtcState state) {
  return state == TtcState::TTC_ENABLED_READY || state == TtcState::TTC_ENABLED_COUNTING ||
         state == TtcState::TTC_ENABLED_HOLDING;
}
// The TTC limit sensor's value: NAN (unknown) until the opener reports it
inline float ttc_seconds_float(uint16_t seconds) {
  return seconds == TTC_SECONDS_UNKNOWN ? NAN : static_cast<float>(seconds);
}

// The opener's first countdown comes about 0.2 s before it reports Counting; one while Holding ends the hold
inline constexpr bool ttc_countdown_shown(TtcState state, uint16_t seconds) {
  return state == TtcState::TTC_ENABLED_COUNTING || (seconds != 0 && ttc_is_active(state));
}

// The low 12 bits of the Security+ 2.0 client ID (also in number/__init__.py)
static constexpr uint32_t CLIENT_ID_BASE = 0x539;
// The same bits of a wall control's ID, sent with LIGHT: after a LIGHT with CLIENT_ID_BASE a wall control
// stops following the lock state. Not for other packets: openers did not take every door command then (#89)
static constexpr uint32_t WALL_CONTROL_ID_BASE = 0x908;

// Obstruction sensor checks (ObstructionInput, obstruction_check(), and the dry contact beam break check)
static constexpr uint32_t OBSTRUCTION_CHECK_PERIOD = 50;       // ms
static constexpr uint32_t OBSTRUCTION_PULSES_LOWER_LIMIT = 3;  // pulses in a check for an awake sensor
// after the sensor last read asleep, before an obstruction is reported
static constexpr uint32_t ASLEEP_SETTLE_MS = 700;

}  // namespace esphome::ratgdo
