"""A dry contact board with a door encoder, from the encoder's two pins to its entities and the cover."""

from __future__ import annotations

import ctypes
from pathlib import Path

import pytest

from tests.door_control.door import SOFT_STOP_GAPS

from .firmware import ENCODER_YAML, SAVED_MS, Board, boot

YAML = (
    """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
"""
    + ENCODER_YAML
    + """switch:
  - {platform: ratgdo, type: reverse_encoder, id: reverse, name: Reverse}
  - {platform: ratgdo, type: led, name: LED, pin: 4}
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
)
BUTTON_PIN, BEAM_PIN, LED_PIN = 1, 3, 4


STEPS = 50  # from end to end
STEP_MS = 150
# The gaps between the steps, slowing down into the end
WHOLE_MOVE = [STEP_MS] * (STEPS - len(SOFT_STOP_GAPS)) + list(SOFT_STOP_GAPS)
PRESS_MS = 500
AT_REST_MS = 12_000
COVER_IDLE, COVER_OPENING, COVER_CLOSING = 0, 1, 2


class EncoderDoor(Board):
    """A door with the encoder on its shaft."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        super().__init__(firmware)
        self.wait(2000)

    @property
    def cover(self) -> tuple[float | None, int]:
        """Position and operation."""
        return self.shown("Door"), self.firmware.cover_operation()

    def beam(self, *, pulses: int, every_ms: int = 50) -> EncoderDoor:
        """The beam sensor for a second: high, with a burst of low pulses at each interval."""
        self.firmware.fw_set_pin(BEAM_PIN, 1)
        for _ in range(1000 // every_ms):
            for _ in range(pulses):
                self.firmware.fw_set_pin(BEAM_PIN, 0)
                self.firmware.fw_set_pin(BEAM_PIN, 1)
            self.wait(every_ms)
        return self

    def part_way(self, steps: int, *, up: bool) -> EncoderDoor:
        """The door goes that far on a command."""
        return self.command("Door", up).steps([STEP_MS] * steps, up=up)

    def until_pressed(self) -> EncoderDoor:
        """The next press of the button, once the door is seen at rest."""
        waited = 0
        while not self.pin(BUTTON_PIN):
            assert waited < AT_REST_MS
            self.wait(100)
            waited += 100
        return self.wait(PRESS_MS + 100)

    def until_stopped(self, *, up: bool, seconds: float) -> EncoderDoor:
        """The door moves at an even speed until ratgdo stops it, a few steps early as it starts late."""
        for _ in range(STEPS):
            if self.pin(BUTTON_PIN):
                break
            self.steps([int(seconds * 1000 / STEPS)], up=up)
        return self

    def moves(self, *, up: bool) -> EncoderDoor:
        """The door goes all the way on a command, and stays there."""
        return self.command("Door", up).steps(WHOLE_MOVE, up=up).wait(AT_REST_MS)


@pytest.fixture
def new_door(firmware: ctypes.CDLL) -> EncoderDoor:
    return EncoderDoor(firmware)


@pytest.fixture
def door(new_door: EncoderDoor) -> EncoderDoor:
    """Closed, with both ends learned."""
    return new_door.moves(up=True).moves(up=False)


def test_the_encoder_sensor_counts_the_steps(new_door: EncoderDoor) -> None:
    assert new_door.shown("Encoder") == 0
    new_door.steps([STEP_MS] * 5, up=True).wait(200)
    assert new_door.shown("Encoder") == 5
    new_door.steps([STEP_MS] * 7, up=False).wait(200)
    assert new_door.shown("Encoder") == -2


def test_the_cover_follows_the_door(door: EncoderDoor) -> None:
    assert door.cover == (0, COVER_IDLE)
    door.part_way(20, up=True).wait(100)
    assert door.cover == (pytest.approx(0.4), COVER_OPENING)
    door.wait(AT_REST_MS)
    assert door.cover == (pytest.approx(0.4), COVER_IDLE)
    door.part_way(10, up=False).wait(100)
    assert door.cover == (pytest.approx(0.2), COVER_CLOSING)


def test_a_position_asked_for_stops_the_door_on_the_way(
    timed_door: EncoderDoor,
) -> None:
    door = timed_door
    gap = int(door.shown("Opening duration") * 1000 / STEPS)
    door.command("Door", 0.5).wait(PRESS_MS + 100)
    assert not door.pin(BUTTON_PIN)
    door.steps([gap] * (STEPS // 2 - 3), up=True)
    assert not door.pin(BUTTON_PIN)
    door.steps([gap] * 2, up=True)
    assert door.pin(BUTTON_PIN)


@pytest.fixture
def timed_door(door: EncoderDoor) -> EncoderDoor:
    """The duration of an opening is known too: it takes a second one."""
    return door.moves(up=True).moves(up=False)


def test_a_position_behind_a_moving_door_turns_it_and_stops_there(
    timed_door: EncoderDoor,
) -> None:
    door = timed_door.part_way(30, up=True).command("Door", 0.3).wait(100)
    assert door.pin(BUTTON_PIN)  # stops it
    door.wait(PRESS_MS).until_pressed()
    door.until_stopped(up=False, seconds=door.shown("Closing duration"))
    assert door.shown("Door") == pytest.approx(0.3, abs=0.08)


def test_the_last_position_wins_while_the_door_stops(timed_door: EncoderDoor) -> None:
    door = timed_door.part_way(20, up=True).command("Door", 0.1).wait(PRESS_MS + 200)
    door.command("Door", 0.8).until_pressed()
    door.until_stopped(up=True, seconds=door.shown("Opening duration"))
    assert door.shown("Door") == pytest.approx(0.8, abs=0.08)


def test_the_durations_of_whole_moves_show(door: EncoderDoor) -> None:
    assert door.shown("Opening duration") is None
    door.moves(up=True)
    seconds = sum(WHOLE_MOVE) / 1000
    assert door.shown("Opening duration") == pytest.approx(seconds, abs=0.5)
    assert door.shown("Closing duration") == pytest.approx(seconds, abs=0.5)


def test_position_and_durations_survive_a_restart(
    library: Path, tmp_path: Path
) -> None:
    names = ("Encoder", "Door", "Opening duration", "Closing duration")
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware).moves(up=True).moves(up=False).moves(up=True)
        door.part_way(20, up=False).wait(AT_REST_MS + SAVED_MS)
        before = [door.shown(name) for name in names]
    assert before[:2] == [30, pytest.approx(0.6)]
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware)
        assert [door.shown(name) for name in names] == before
        assert door.cover == (pytest.approx(0.6), COVER_IDLE)


def test_the_reverse_switch_turns_the_position_around(door: EncoderDoor) -> None:
    door.part_way(20, up=True).wait(AT_REST_MS)
    assert door.shown("Reverse") == 0
    door.command("Reverse").wait(200)
    assert door.shown("Reverse") == 1
    assert door.shown("Door") == pytest.approx(0.6)


def test_a_reversal_that_cannot_be_saved_is_not_made(door: EncoderDoor) -> None:
    door.part_way(20, up=True).wait(AT_REST_MS)
    position = door.shown("Door")
    door.firmware.reverse_saves_fail()
    door.command("Reverse").wait(200)
    assert (door.shown("Reverse"), door.shown("Door")) == (0, position)


def test_the_reverse_switch_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        EncoderDoor(firmware).command("Reverse").wait(SAVED_MS + 2000)
    with boot(library, tmp_path) as firmware:
        door = EncoderDoor(firmware)
        assert door.shown("Reverse") == 1
        door.command("Door", 1).steps([STEP_MS] * 5, up=False).wait(100)
        assert door.cover[1] == COVER_OPENING


def test_the_led_switch_sets_its_pin(new_door: EncoderDoor) -> None:
    """Beside the reverse switch, which is the same class."""
    assert not new_door.pin(LED_PIN)
    new_door.command("LED", 1).wait(100)
    assert (new_door.pin(LED_PIN), new_door.shown("LED")) == (True, 1)
    new_door.command("LED", 0).wait(100)
    assert (new_door.pin(LED_PIN), new_door.shown("LED")) == (False, 0)


def test_the_reset_button_forgets_the_ends(door: EncoderDoor) -> None:
    door.part_way(20, up=True).wait(AT_REST_MS)
    door.command("Reset").wait(200)
    assert door.shown("Encoder") == 0
    # Without the ends the count says nothing about the position
    door.steps([STEP_MS] * 20, up=True).wait(200)
    assert door.shown("Door") == pytest.approx(0.4)


def test_the_obstruction_sensor_shows_the_beam(new_door: EncoderDoor) -> None:
    assert new_door.beam(pulses=7).shown("Obstruction") == 0
    assert new_door.beam(pulses=0).shown("Obstruction") == 1
    assert new_door.beam(pulses=7).shown("Obstruction") == 0


def test_three_beam_pulses_are_too_few_for_a_clear_beam(new_door: EncoderDoor) -> None:
    new_door.beam(pulses=7).beam(pulses=0)
    # No more than three fall into one check
    new_door.beam(pulses=1, every_ms=30)
    assert new_door.shown("Obstruction") == 1


def test_the_covers_stop_presses_the_button_of_a_moving_door(door: EncoderDoor) -> None:
    door.part_way(20, up=True)
    assert not door.pin(BUTTON_PIN)
    door.firmware.cover_stop()
    assert door.wait(100).pin(BUTTON_PIN)


def test_the_covers_stop_presses_nothing_at_rest(door: EncoderDoor) -> None:
    door.firmware.cover_stop()
    assert not door.wait(100).pin(BUTTON_PIN)


def test_the_covers_toggle_closes_an_open_door(door: EncoderDoor) -> None:
    door.moves(up=True)
    door.firmware.cover_toggle()
    assert door.wait(100).pin(BUTTON_PIN)
    assert door.steps([STEP_MS] * 10, up=False).cover[1] == COVER_CLOSING
