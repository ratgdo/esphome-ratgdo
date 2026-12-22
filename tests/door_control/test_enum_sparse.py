"""ENUM_SPARSE (macros.h): to_<name>() maps each listed value to itself and anything else to the default;
<name>_to_string() gives each listed value its name and anything else UNKNOWN."""

from __future__ import annotations

import pytest

from .door import Door, enum_name

# A default no enum below lists and no test feeds in, so only a value that falls through to it matches
DEFAULT = 0x7E

BATTERY_STATE = {
    0x00: "UNKNOWN",
    0x01: "NO_BATTERY",
    0x02: "BATTERY_CONNECTED",
    0x03: "LOW_BATTERY",
    0x04: "ON_BATTERY",
    0x05: "POWER_LOST",
    0x06: "CHARGING",
    0x07: "CHARGE_STARTED",
    0x08: "FULL",
}
TTC_STATE = {
    0x00: "TTC_UNKNOWN",
    0x02: "TTC_ENABLED_COUNTING",
    0x09: "TTC_DISABLED",
    0x0A: "TTC_ENABLED_HOLDING",
    0x0B: "TTC_CLOSING_ALERT",
    0x0C: "TTC_ENABLED_READY",
    0x0D: "TTC_INITIALIZING_ENABLED",
    0x0E: "TTC_INITIALIZING_DISABLED",
}
SECPLUS1_COMMAND_TYPE = {
    0x30: "TOGGLE_DOOR_PRESS",
    0x31: "TOGGLE_DOOR_RELEASE",
    0x32: "TOGGLE_LIGHT_PRESS",
    0x33: "TOGGLE_LIGHT_RELEASE",
    0x34: "TOGGLE_LOCK_PRESS",
    0x35: "TOGGLE_LOCK_RELEASE",
    0x37: "QUERY_DOOR_STATUS_0x37",
    0x38: "QUERY_DOOR_STATUS",
    0x39: "OBSTRUCTION",
    0x3A: "QUERY_OTHER_STATUS",
    0xFF: "UNKNOWN",
}
SECPLUS2_COMMAND_TYPE = {
    0x000: "UNKNOWN",
    0x080: "GET_STATUS",
    0x081: "STATUS",
    0x084: "OBST_1",
    0x085: "OBST_2",
    0x09C: "GET_BATTERY",
    0x09D: "BATTERY_STATUS",
    0x0A0: "TTC_GET_STATE",
    0x0A1: "TTC_STATE",
    0x181: "LEARN",
    0x18C: "LOCK",
    0x280: "DOOR_ACTION",
    0x281: "LIGHT",
    0x284: "MOTOR_ON",
    0x285: "MOTION",
    0x307: "GET_PAIRED_DEVICES",
    0x308: "PAIRED_DEVICES",
    0x30D: "CLEAR_PAIRED_DEVICES",
    0x391: "LEARN_1",
    0x392: "PING",
    0x393: "PING_RESP",
    0x400: "TTC_GET_LIMIT",
    0x401: "TTC_LIMIT",
    0x402: "TTC_SET_LIMIT",
    0x408: "TTC_ACTION",
    0x409: "TTC_GET_COUNTDOWN",
    0x40A: "TTC_COUNTDOWN",
    0x48B: "GET_OPENINGS",
    0x48C: "OPENINGS",
}

BATTERY_STATE_UNLISTED = [0x09, 0x7F, 0xFF]
# 0x01 is a wall control's ack, not a state
TTC_STATE_UNLISTED = [0x01, 0x03, 0x08, 0x0F, 0x7F, 0xFF]
SECPLUS1_COMMAND_TYPE_UNLISTED = [0x00, 0x2F, 0x36, 0x3B, 0x7F, 0xFE]
SECPLUS2_COMMAND_TYPE_UNLISTED = [0x001, 0x07F, 0x082, 0x30E, 0x40B, 0x48D, 0xFFF]


@pytest.mark.parametrize("value", BATTERY_STATE)
def test_battery_state_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_battery_state(value, DEFAULT) == value


@pytest.mark.parametrize("value", BATTERY_STATE_UNLISTED)
def test_battery_state_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_battery_state(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", TTC_STATE)
def test_ttc_state_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_ttc_state(value, DEFAULT) == value


@pytest.mark.parametrize("value", TTC_STATE_UNLISTED)
def test_ttc_state_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_ttc_state(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", SECPLUS1_COMMAND_TYPE)
def test_secplus1_command_type_known(sp1: Door, value: int) -> None:
    assert sp1.lib.dc_sp1_to_command_type(value, DEFAULT) == value


@pytest.mark.parametrize("value", SECPLUS1_COMMAND_TYPE_UNLISTED)
def test_secplus1_command_type_unknown(sp1: Door, value: int) -> None:
    assert sp1.lib.dc_sp1_to_command_type(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", SECPLUS2_COMMAND_TYPE)
def test_secplus2_command_type_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_sp2_to_command_type(value, DEFAULT) == value


@pytest.mark.parametrize("value", SECPLUS2_COMMAND_TYPE_UNLISTED)
def test_secplus2_command_type_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_sp2_to_command_type(value, DEFAULT) == DEFAULT


# Rows of (enum, value, name) for each build the enums are in; dc_enum_name() keys them by type
SP2_NAMED = [
    *(("BatteryState", value, name) for value, name in BATTERY_STATE.items()),
    *(("TtcState", value, name) for value, name in TTC_STATE.items()),
    *(
        ("secplus2::CommandType", value, name)
        for value, name in SECPLUS2_COMMAND_TYPE.items()
    ),
]
SP2_UNLISTED = [
    *(("BatteryState", value) for value in BATTERY_STATE_UNLISTED),
    *(("TtcState", value) for value in TTC_STATE_UNLISTED),
    *(("secplus2::CommandType", value) for value in SECPLUS2_COMMAND_TYPE_UNLISTED),
]
SP1_NAMED = [
    ("secplus1::CommandType", value, name)
    for value, name in SECPLUS1_COMMAND_TYPE.items()
]
SP1_UNLISTED = [
    ("secplus1::CommandType", value) for value in SECPLUS1_COMMAND_TYPE_UNLISTED
]


@pytest.mark.parametrize(("enum", "value", "name"), SP2_NAMED)
def test_name(sp2: Door, enum: str, value: int, name: str) -> None:
    assert enum_name(sp2.lib, enum, value) == name


@pytest.mark.parametrize(("enum", "value"), SP2_UNLISTED)
def test_name_unlisted(sp2: Door, enum: str, value: int) -> None:
    assert enum_name(sp2.lib, enum, value) == "UNKNOWN"


@pytest.mark.parametrize(("enum", "value", "name"), SP1_NAMED)
def test_secplus1_name(sp1: Door, enum: str, value: int, name: str) -> None:
    assert enum_name(sp1.lib, enum, value) == name


@pytest.mark.parametrize(("enum", "value"), SP1_UNLISTED)
def test_secplus1_name_unlisted(sp1: Door, enum: str, value: int) -> None:
    assert enum_name(sp1.lib, enum, value) == "UNKNOWN"
