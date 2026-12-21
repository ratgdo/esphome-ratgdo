"""to_<name>() from ENUM_SPARSE (macros.h): each listed value maps to itself, anything else to the default."""

from __future__ import annotations

import pytest

from .door import Door

# A default no enum below lists and no test feeds in, so only a value that falls through to it matches
DEFAULT = 0x7E

BATTERY_STATE = [0x00, 0x06, 0x08]
TTC_STATE = [0x00, 0x02, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E]
SECPLUS1_COMMAND_TYPE = [
    0x30,
    0x31,
    0x32,
    0x33,
    0x34,
    0x35,
    0x37,
    0x38,
    0x39,
    0x3A,
    0xFF,
]
SECPLUS2_COMMAND_TYPE = [
    0x000,
    0x080,
    0x081,
    0x084,
    0x085,
    0x09D,
    0x0A0,
    0x0A1,
    0x181,
    0x18C,
    0x280,
    0x281,
    0x284,
    0x285,
    0x307,
    0x308,
    0x30D,
    0x391,
    0x392,
    0x393,
    0x400,
    0x401,
    0x402,
    0x408,
    0x409,
    0x40A,
    0x48B,
    0x48C,
]


@pytest.mark.parametrize("value", BATTERY_STATE)
def test_battery_state_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_battery_state(value, DEFAULT) == value


@pytest.mark.parametrize("value", [0x01, 0x05, 0x07, 0x09, 0x7F, 0xFF])
def test_battery_state_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_battery_state(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", TTC_STATE)
def test_ttc_state_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_ttc_state(value, DEFAULT) == value


# 0x01 is a wall control's ack, not a state
@pytest.mark.parametrize("value", [0x01, 0x03, 0x08, 0x0F, 0x7F, 0xFF])
def test_ttc_state_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_to_ttc_state(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", SECPLUS1_COMMAND_TYPE)
def test_secplus1_command_type_known(sp1: Door, value: int) -> None:
    assert sp1.lib.dc_sp1_to_command_type(value, DEFAULT) == value


@pytest.mark.parametrize("value", [0x00, 0x2F, 0x36, 0x3B, 0x7F, 0xFE])
def test_secplus1_command_type_unknown(sp1: Door, value: int) -> None:
    assert sp1.lib.dc_sp1_to_command_type(value, DEFAULT) == DEFAULT


@pytest.mark.parametrize("value", SECPLUS2_COMMAND_TYPE)
def test_secplus2_command_type_known(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_sp2_to_command_type(value, DEFAULT) == value


@pytest.mark.parametrize("value", [0x001, 0x07F, 0x082, 0x30E, 0x40B, 0x48D, 0xFFF])
def test_secplus2_command_type_unknown(sp2: Door, value: int) -> None:
    assert sp2.lib.dc_sp2_to_command_type(value, DEFAULT) == DEFAULT
