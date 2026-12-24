"""A dry contact board with a door encoder, from the encoder's two pins to its entities and the cover."""

from __future__ import annotations

from collections.abc import Sequence
import ctypes
from pathlib import Path

import pytest

from tests.door_control.door import SOFT_STOP_GAPS

from .firmware import SAVED_MS, boot, command, state

YAML = """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
  encoder_pin_a: 7
  encoder_pin_b: 8
  encoder_sensor: encoder
sensor:
  - {platform: ratgdo, id: encoder, type: encoder, name: Encoder}
switch:
  - {platform: ratgdo, type: reverse_encoder, name: Reverse}
button:
  - {platform: ratgdo, type: reset_encoder_calibration, name: Reset}
number:
  - {platform: ratgdo, type: opening_duration, name: Opening duration}
  - {platform: ratgdo, type: closing_duration, name: Closing duration}
cover:
  - {platform: ratgdo, id: cover_door, name: Door}
binary_sensor:
  - {platform: ratgdo, type: obstruction, name: Obstruction}
"""
BUTTON_PIN, PIN_A, PIN_B = 1, 7, 8
# The levels of A and B through one step
LEVELS_UP = ((1, 0), (1, 1), (0, 1), (0, 0))
LEVELS_DOWN = ((0, 1), (1, 1), (1, 0), (0, 0))


STEPS = 50  # from end to end
AT_REST_MS = 12_000
CLOSED, STOPPED, OPENING = 2, 3, 4  # door_state()
COVER_IDLE, COVER_OPENING, COVER_CLOSING = 0, 1, 2


class EncoderDoor:
    """A door with the encoder on its shaft."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        self.firmware = firmware
        self.wait(2000)

    def wait(self, ms: int) -> EncoderDoor:
        self.firmware.fw_run(ms)
        return self

    def command(self, name: str, value: float = 1) -> EncoderDoor:
        command(self.firmware, name, value)
        return self

    def shown(self, name: str) -> float | None:
        return state(self.firmware, name)

    @property
    def cover(self) -> tuple[float | None, int]:
        """Position and operation."""
        return self.shown("Door"), self.firmware.cover_operation()

    def steps(self, gaps: Sequence[int], *, up: bool) -> EncoderDoor:
        """One step after each of the gaps."""
        for gap in gaps:
            self.wait(gap)
            for a, b in LEVELS_UP if up else LEVELS_DOWN:
                self.firmware.fw_set_pin(PIN_A, a)
                self.firmware.fw_set_pin(PIN_B, b)
        return self

    def moves(self, *, up: bool) -> EncoderDoor:
        """The door goes all the way on a command, slowing down into the end, and stays there."""
        slowing = [150] * (STEPS - len(SOFT_STOP_GAPS)) + list(SOFT_STOP_GAPS)
        return self.command("Door", up).steps(slowing, up=up).wait(AT_REST_MS)


@pytest.fixture
def new_door(firmware: ctypes.CDLL) -> EncoderDoor:
    return EncoderDoor(firmware)


@pytest.fixture
def door(new_door: EncoderDoor) -> EncoderDoor:
    """Closed, with both ends learned."""
    return new_door.moves(up=True).moves(up=False)


def test_the_encoder_sensor_counts_the_steps(new_door: EncoderDoor) -> None:
    assert new_door.shown("Encoder") == 0
    new_door.steps([150] * 5, up=True).wait(200)
    assert new_door.shown("Encoder") == 5
    new_door.steps([150] * 7, up=False).wait(200)
    assert new_door.shown("Encoder") == -2


def test_the_cover_follows_the_door(door: EncoderDoor) -> None:
    assert door.cover == (0, COVER_IDLE)
    door.command("Door", 1).steps([150] * 20, up=True).wait(100)
    assert door.cover == (pytest.approx(0.4), COVER_OPENING)
    door.wait(AT_REST_MS)
    assert door.cover == (pytest.approx(0.4), COVER_IDLE)
    door.command("Door", 0).steps([150] * 10, up=False).wait(100)
    assert door.cover == (pytest.approx(0.2), COVER_CLOSING)


def test_a_position_asked_for_stops_the_door_on_the_way(door: EncoderDoor) -> None:
    door.moves(up=True).moves(up=False)  # how long an opening takes is known: 14 s
    door.command("Door", 0.5).wait(100)
    assert door.firmware.fw_pin(BUTTON_PIN)
    door.steps([240] * 22, up=True)
    assert not door.firmware.fw_pin(BUTTON_PIN)
    pressed = [
        door.steps([240], up=True).firmware.fw_pin(BUTTON_PIN) for _ in range(12)
    ]
    assert any(pressed)


def test_the_durations_of_whole_moves_show(door: EncoderDoor) -> None:
    assert door.shown("Opening duration") is None
    door.moves(up=True)
    seconds = (150 * (STEPS - len(SOFT_STOP_GAPS)) + sum(SOFT_STOP_GAPS)) / 1000
    assert door.shown("Opening duration") == pytest.approx(seconds, abs=0.5)
    assert door.shown("Closing duration") == pytest.approx(seconds, abs=0.5)


def test_position_and_durations_survive_a_restart(
    library: Path, tmp_path: Path
) -> None:
    names = ("Encoder", "Door", "Opening duration", "Closing duration")
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware).moves(up=True).moves(up=False).moves(up=True)
        door.command("Door", 0).steps([150] * 20, up=False).wait(AT_REST_MS + SAVED_MS)
        before = [door.shown(name) for name in names]
    assert before[:2] == [30, pytest.approx(0.6)]
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware)
        assert [door.shown(name) for name in names] == before
        assert firmware.door_state() == STOPPED


def test_the_reverse_switch_turns_the_position_around(door: EncoderDoor) -> None:
    door.command("Door", 1).steps([150] * 20, up=True).wait(AT_REST_MS)
    assert door.shown("Reverse") == 0
    door.command("Reverse").wait(200)
    assert door.shown("Reverse") == 1
    assert door.shown("Door") == pytest.approx(0.6)


def test_the_reverse_switch_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        EncoderDoor(firmware).command("Reverse").wait(SAVED_MS + 2000)
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware)
        assert door.shown("Reverse") == 1
        door.command("Door", 1).steps([150] * 5, up=False)
        assert firmware.door_state() == OPENING


def test_the_reset_button_forgets_the_ends(door: EncoderDoor) -> None:
    door.command("Door", 1).steps([150] * 20, up=True).wait(AT_REST_MS)
    door.command("Reset").wait(200)
    assert door.shown("Encoder") == 0
    # Without the ends the count says nothing about the position
    door.steps([150] * 20, up=True).wait(200)
    assert door.shown("Door") == pytest.approx(0.4)
