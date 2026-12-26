"""The gap between two pulses of a dry contact board's beam sensor, from the pin to the reversal, around
the start of a close."""

from __future__ import annotations

import ctypes

import pytest

from .firmware import CLOSING, OPEN, OPENING, Board

BEAM_PIN, OPEN_PIN, CLOSED_PIN = 3, 4, 5
PERIOD_US = 3000  # between two pulses of the sensor
BLOCKED_US = 30_000
LOOPS_IN_A_CHECK = 4

YAML = f"""
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: {BEAM_PIN}
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
cover:
  - {{platform: ratgdo, name: Door}}
binary_sensor:
  - {{platform: gpio, id: open_limit, pin: {OPEN_PIN}, trigger_on_initial_state: true}}
  - {{platform: gpio, id: close_limit, pin: {CLOSED_PIN}, trigger_on_initial_state: true}}
  - {{platform: ratgdo, type: obstruction, name: Obstruction}}
"""


class BeamDoor(Board):
    """The sensor pulses while the loop runs."""

    def beam(self, loops: int) -> BeamDoor:
        for _ in range(loops):
            for _ in range(6):
                self.blocked(PERIOD_US)
            self.firmware.run_loop()
        return self

    def blocked(self, us: int = BLOCKED_US) -> BeamDoor:
        """No pulse for us, then a low one."""
        self.firmware.pass_us(us)
        self.firmware.fw_set_pin(BEAM_PIN, 1)
        self.firmware.fw_set_pin(BEAM_PIN, 0)
        return self

    def leaves_open(self) -> BeamDoor:
        self.firmware.fw_set_pin(OPEN_PIN, 0)
        self.firmware.run_loop()
        assert self.state == CLOSING
        return self

    @property
    def state(self) -> int:
        return self.firmware.door_state()


@pytest.fixture(params=range(LOOPS_IN_A_CHECK))
def door(firmware: ctypes.CDLL, request: pytest.FixtureRequest) -> BeamDoor:
    """At the open limit, the sensor's rate learned; at each point between two checks."""
    firmware.fw_set_pin(OPEN_PIN, 1)
    door = BeamDoor(firmware).beam(400)
    assert door.state == OPEN
    assert door.shown("Obstruction") == 0
    return door.beam(request.param)


def test_a_break_over_before_the_close_is_no_reversal(door: BeamDoor) -> None:
    door.blocked().leaves_open().beam(20)
    assert door.state == CLOSING
    assert door.shown("Obstruction") == 0


def test_a_break_just_after_the_close_began_is_the_reversal(door: BeamDoor) -> None:
    door.leaves_open().blocked().beam(20)
    assert door.state == OPENING


def test_a_break_that_lasts_into_the_close_is_the_reversal(door: BeamDoor) -> None:
    door.firmware.pass_us(PERIOD_US * 2)
    door.leaves_open().blocked(PERIOD_US * 2).beam(20)
    assert door.state == OPENING
