"""<name>_to_string() from ENUM (macros.h): each value gives its name, anything past the last gives UNKNOWN."""

from __future__ import annotations

import pytest

from .door import Door, enum_name

# The names of each ENUM() enum in ratgdo_state.h, in value order from 0; the vehicle sensor enums
# are left out because the harness builds without RATGDO_USE_VEHICLE_SENSORS. PairedDevice::UNKNOWN is
# 0xff, but ENUM() names it by its place in the list, so 5 gives UNKNOWN as well.
ENUM_NAMES = {
    "DoorState": ["UNKNOWN", "OPEN", "CLOSED", "STOPPED", "OPENING", "CLOSING"],
    "DoorActionDelayed": ["NO", "YES"],
    "LightState": ["OFF", "ON", "UNKNOWN"],
    "LockState": ["UNLOCKED", "LOCKED", "UNKNOWN"],
    "MotionState": ["CLEAR", "DETECTED", "UNKNOWN"],
    "ObstructionState": ["OBSTRUCTED", "CLEAR", "UNKNOWN"],
    "MotorState": ["OFF", "ON", "UNKNOWN"],
    "ManuallyOperatedState": ["NO", "YES"],
    "CloseRefusedState": ["NO", "YES"],
    "ButtonState": ["PRESSED", "RELEASED", "UNKNOWN"],
    "LearnState": ["INACTIVE", "ACTIVE", "UNKNOWN"],
    "PairedDevice": ["ALL", "REMOTE", "KEYPAD", "WALL_CONTROL", "ACCESSORY", "UNKNOWN"],
    "LightAction": ["OFF", "ON", "TOGGLE", "UNKNOWN"],
    "LockAction": ["UNLOCK", "LOCK", "TOGGLE", "UNKNOWN"],
    "DoorAction": ["CLOSE", "OPEN", "TOGGLE", "STOP", "UNKNOWN"],
}

NAMED = [
    (enum, value, name)
    for enum, names in ENUM_NAMES.items()
    for value, name in enumerate(names)
]
PAST_THE_END = [
    (enum, value) for enum, names in ENUM_NAMES.items() for value in (len(names), 0xFF)
]


@pytest.mark.parametrize(("enum", "value", "name"), NAMED)
def test_enum_name(sp2: Door, enum: str, value: int, name: str) -> None:
    assert enum_name(sp2.lib, enum, value) == name


@pytest.mark.parametrize(("enum", "value"), PAST_THE_END)
def test_enum_name_past_the_end(sp2: Door, enum: str, value: int) -> None:
    assert enum_name(sp2.lib, enum, value) == "UNKNOWN"
