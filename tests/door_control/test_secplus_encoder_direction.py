"""Security+ with an encoder: which way it counts is learned from the opener's OPENING and CLOSING
reports, on both versions, normal and reversed.

A report teaches the direction only from steps of the move it reports. The opener can report a move
before its first step, and then the last steps are still those of the move before it: the end the
move leads to teaches the direction, from the steps since that report.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes
from typing import NamedTuple

import pytest

from .door import (
    ENC_SAVED_DIRECTION_KNOWN,
    ENC_SAVED_REVERSE,
    END_STEPS,
    Door,
    EndStep,
    known_bug,
    saved_calibration,
)

LEARNED = "Auto-calibrated encoder direction"


class Wiring(NamedTuple):
    """A door whose opening steps are `up`, with 0 to 100 steps of travel."""

    up: int

    @property
    def reverse(self) -> bool:
        return self.up < 0

    def at(self, position: int) -> int:
        """The count this many percent open."""
        return position if self.up > 0 else 100 - position


@pytest.fixture(params=["secplus1_enc", "secplus2_enc"])
def door(
    request: pytest.FixtureRequest, door_lib: Callable[[str], ctypes.CDLL]
) -> Iterator[Door]:
    d = Door(door_lib(request.param))
    yield d
    d.close_handle()


@pytest.fixture(params=[+1, -1], ids=["normal", "reversed"])
def wiring(request: pytest.FixtureRequest) -> Wiring:
    return Wiring(request.param)


def _at(d: Door, wiring: Wiring, position: int, *, wrong: bool = False) -> Door:
    """A calibrated door at rest `position` percent open; wrong: its direction set the wrong way."""
    reverse = wiring.reverse != wrong
    d.reverse(reverse).calibrated(at=wiring.at(position), reverse=reverse)
    return d.received("STOPPED").wait(1000)


def _saved_reverse(d: Door, mark: int) -> bool:
    """The direction of the last calibration saved."""
    saves = d.since(mark, "save")
    assert saves, d.trace(mark)
    *_, min_cal, _ = saved_calibration(saves[-1])
    assert min_cal & ENC_SAVED_DIRECTION_KNOWN, d.trace(mark)
    return bool(min_cal & ENC_SAVED_REVERSE)


SAVES_THE_DIRECTION = pytest.mark.parametrize(
    "door",
    [
        pytest.param(
            "secplus1_enc",
            marks=known_bug("Security+ 1.0 forgets the learned direction at a restart"),
        ),
        "secplus2_enc",
    ],
    indirect=True,
)


@pytest.mark.parametrize("pause", [500, 1900], ids=["0.5s", "1.9s"])
def test_reversal_reported_before_its_first_step_keeps_the_direction(
    door: Door, wiring: Wiring, pause: int
) -> None:
    """#919: the door opens 40 steps, and CLOSING comes before the first closing step."""
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).steps(40, wiring.up, 150).wait(pause)
    m = door.mark()
    door.received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse
    assert door.door_position == 0.35, door.trace(m)


def test_close_reversed_before_its_first_opening_step_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """The other way round, as a beam break does it: closing, then OPENING before a step up."""
    _at(door, wiring, 100)
    door.received("CLOSING").wait(300).steps(40, -wiring.up, 150).wait(500)
    m = door.mark()
    door.received("OPENING").wait(300).steps(5, wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.door_position == 0.65, door.trace(m)


@pytest.mark.parametrize("steps", [1, 2, 3, 10])
def test_reversal_reported_after_its_first_steps_keeps_the_direction(
    door: Door, wiring: Wiring, steps: int
) -> None:
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).steps(40, wiring.up, 150).wait(500)
    m = door.mark()
    door.steps(steps, -wiring.up, 150).received("CLOSING")
    door.wait(150).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_two_reversals_before_a_step_keep_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """Opening, then CLOSING and OPENING again before any step: the steps are the first move's."""
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).steps(40, wiring.up, 150)
    m = door.mark()
    door.wait(500).received("CLOSING").wait(500).received("OPENING").wait(500)
    door.received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_move_after_a_stop_reported_before_its_first_step_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """Opening, STOPPED, then CLOSING within 2 s of the last opening step."""
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).steps(40, wiring.up, 150)
    m = door.mark()
    door.wait(300).received("STOPPED").wait(1000).received("CLOSING")
    door.wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.door_position == 0.35, door.trace(m)


@pytest.mark.parametrize("pause", [500, 1900], ids=["0.5s", "1.9s"])
def test_move_after_a_soft_stop_landing_keeps_the_direction(
    door: Door, wiring: Wiring, pause: int
) -> None:
    """A full opening move slowing into the end, OPEN at its last step, then CLOSING before the
    first closing step."""
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).soft_stop_steps(100, wiring.up).received("OPEN")
    m = door.mark()
    door.wait(pause).received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.door_position == 0.95, door.trace(m)


def test_move_after_steps_past_an_early_open_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """OPEN comes while the door still settles, its last steps after the report."""
    _at(door, wiring, 0)
    door.received("OPENING").wait(300).steps(97, wiring.up, 150).received("OPEN")
    for gap in (500, 1300, 2000):
        door.wait(gap).steps(1, wiring.up)
    m = door.mark()
    door.wait(500).received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


@pytest.mark.parametrize("wrong", [False, True], ids=["right", "wrong"])
def test_first_move_reported_after_its_first_step_teaches_the_direction(
    door: Door, wiring: Wiring, wrong: bool
) -> None:
    _at(door, wiring, 50, wrong=wrong)
    m = door.mark()
    door.steps(1, wiring.up).wait(100).received("OPENING").wait(100)
    assert len(door.logs(LEARNED, m)) == wrong, door.trace(m)
    door.steps(9, wiring.up, 150)
    assert door.reversed == wiring.reverse
    assert door.door_position == 0.6, door.trace(m)


@pytest.mark.parametrize("wrong", [False, True], ids=["right", "wrong"])
def test_first_move_reported_before_its_first_step_teaches_nothing(
    door: Door, wiring: Wiring, wrong: bool
) -> None:
    """Nothing to compare with yet, and STOPPED does not say which way the door went; the next
    move reported after a step teaches it."""
    _at(door, wiring, 50, wrong=wrong)
    m = door.mark()
    door.received("OPENING").wait(300).steps(10, wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    door.received("STOPPED").wait(12000).steps(1, -wiring.up).received("CLOSING")
    assert door.reversed == wiring.reverse, door.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_full_move_reported_before_its_first_step_teaches_the_direction(
    door: Door, case: EndStep
) -> None:
    """A door not calibrated yet, its direction the wrong way: the opener reports each move before
    the first step, and the end it lands at shows which way the steps went."""
    door.load(0, 0, 0, False, False).reverse(not case.reverse)
    door.received(case.other).wait(1000)
    door.received(case.returning).wait(5).soft_stop_steps(20, -case.away)
    door.received(case.end)
    assert door.reversed == case.reverse, door.trace()


def test_door_opened_with_the_direction_wrong_stays_open(
    door: Door, wiring: Wiring
) -> None:
    """The door settles into the end after OPEN. Those steps show it opening, as with the direction
    right, and not closing and CLOSED."""
    _at(door, wiring, 0, wrong=True)
    door.received("OPENING").wait(5).steps(95, wiring.up, 150).received("OPEN")
    m = door.mark()
    door.wait(300).steps(5, wiring.up, 600).wait(12000)
    assert door.states(m) == ["OPENING", "OPEN"], door.trace(m)
    assert door.door_position == 1.0, door.trace(m)


@SAVES_THE_DIRECTION
def test_direction_learned_at_the_end_of_a_move_is_saved(
    door: Door, wiring: Wiring
) -> None:
    _at(door, wiring, 0, wrong=True)
    m = door.mark()
    door.received("OPENING").wait(5).soft_stop_steps(100, wiring.up).received("OPEN")
    assert _saved_reverse(door, m) == wiring.reverse, door.trace(m)


def test_end_the_move_did_not_lead_to_teaches_nothing(
    door: Door, wiring: Wiring
) -> None:
    """OPEN after a CLOSING, with the door still short of the open end by the count."""
    _at(door, wiring, 100)
    m = door.mark()
    door.received("CLOSING").wait(5).steps(5, -wiring.up, 150).received("OPEN")
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_end_reached_after_a_reversal_near_it_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """Steps taken before the opener reports the reversal are not the way to the end."""
    _at(door, wiring, 100)
    m = door.mark()
    door.received("CLOSING").wait(5).steps(5, -wiring.up, 150)
    door.received("OPENING").steps(1, wiring.up).received("OPEN")
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_end_reached_after_settling_steps_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """A door as good as open that is told to open: a few steps say nothing of the way."""
    _at(door, wiring, 98)
    m = door.mark()
    door.received("OPENING").wait(5).steps(3, -wiring.up, 150).received("OPEN")
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


@pytest.mark.parametrize("back", [1, 3])
def test_steps_back_at_the_end_keep_the_direction(
    door: Door, wiring: Wiring, back: int
) -> None:
    """The door lands and springs back before OPEN comes."""
    _at(door, wiring, 0)
    m = door.mark()
    door.received("OPENING").wait(5).soft_stop_steps(100, wiring.up)
    door.wait(300).steps(back, -wiring.up, 100).received("OPEN").wait(12000)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_step_back_before_a_late_closed_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """The encoder's stop is taken in before the door settles back a step: that step begins a move
    of its own, and is not the way the door closed."""
    _at(door, wiring, 100)
    m = door.mark()
    door.received("CLOSING").wait(5).soft_stop_steps(100, -wiring.up).wait(12000)
    door.steps(1, wiring.up).received("CLOSED")
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_late_open_teaches_the_direction(door: Door, wiring: Wiring) -> None:
    """OPEN comes only after the encoder's stop was taken in."""
    _at(door, wiring, 0, wrong=True)
    door.received("OPENING").wait(5).soft_stop_steps(100, wiring.up).wait(12000)
    door.received("OPEN")
    assert door.reversed == wiring.reverse, door.trace()


def test_open_after_a_stop_on_the_way_teaches_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """The door goes on the same way so soon that the encoder sees one move."""
    _at(door, wiring, 0, wrong=True)
    door.received("OPENING").wait(5).steps(40, wiring.up, 150).received("STOPPED")
    door.wait(1000).received("OPENING").wait(5).soft_stop_steps(60, wiring.up)
    door.received("OPEN")
    assert door.reversed == wiring.reverse, door.trace()


def test_calibration_reset_in_a_move_still_lets_its_end_teach(
    door: Door, wiring: Wiring
) -> None:
    """The count starts again from 0 on the way: the steps since OPENING still count."""
    _at(door, wiring, 0, wrong=True)
    door.received("OPENING").wait(5).steps(97, wiring.up, 150).reset_calibration()
    door.steps(3, wiring.up, 500).received("OPEN")
    assert door.reversed == wiring.reverse, door.trace()


def test_wrong_direction_is_right_by_the_move_after_a_full_one(
    door: Door, wiring: Wiring
) -> None:
    """Whether or not the end of the first full move teaches it, a step before the report of the
    next one does."""
    _at(door, wiring, 0, wrong=True)
    door.received("OPENING").wait(300).soft_stop_steps(100, wiring.up).received("OPEN")
    door.wait(12000).steps(1, -wiring.up).received("CLOSING")
    assert door.reversed == wiring.reverse, door.trace()


def test_wrong_direction_is_learned_when_the_encoder_shows_the_move_first(
    door: Door, wiring: Wiring
) -> None:
    """The opener's report is late, so the encoder already shows the move, the wrong way: the
    report still puts the direction right."""
    _at(door, wiring, 50, wrong=True)
    m = door.mark()
    door.steps(16, wiring.up, 150)
    assert door.states(m) == ["CLOSING"], door.trace(m)
    door.received("OPENING")
    assert door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_wrong_direction_is_learned_when_a_stopped_move_carries_on(
    door: Door, wiring: Wiring
) -> None:
    """Opening, STOPPED, and the encoder's stop is taken in too. The door then opens again, and its
    first step, the same way as the last ones, is a new move's: OPENING after it teaches."""
    _at(door, wiring, 20, wrong=True)
    door.received("OPENING").wait(300).steps(20, wiring.up, 150)
    door.wait(300).received("STOPPED").wait(12000)
    m = door.mark()
    door.steps(1, wiring.up).received("OPENING")
    assert door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_reversal_of_a_move_the_encoder_showed_first_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """The encoder shows OPENING before the opener reports it, so the report changes nothing shown.
    It still counts: CLOSING before the first closing step is a reversal, and teaches nothing."""
    _at(door, wiring, 20)
    m = door.mark()
    door.steps(16, wiring.up, 150)
    assert door.states(m) == ["OPENING"], door.trace(m)
    door.received("OPENING").steps(8, wiring.up, 150).wait(500)
    door.received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_move_after_one_reported_only_at_its_end_keeps_the_direction(
    door: Door, wiring: Wiring
) -> None:
    """The opener reports nothing of the opening but its OPEN; the steps are that move's, not those
    of the CLOSING that comes before its own first step."""
    _at(door, wiring, 90)
    m = door.mark()
    door.steps(10, wiring.up, 150).received("OPEN").wait(500)
    door.received("CLOSING").wait(300).steps(5, -wiring.up, 150)
    assert not door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_direction_is_learned_while_uncalibrated(door: Door, wiring: Wiring) -> None:
    """A new door: no end is known, and the first move teaches the direction."""
    door.load(0, 0, 0, False, False)
    door.received("CLOSED").wait(1000)
    door.steps(1, wiring.up).received("OPENING").wait(150).steps(5, wiring.up, 150)
    assert door.reversed == wiring.reverse, door.trace()


@SAVES_THE_DIRECTION
def test_saved_wrong_direction_is_put_right_and_saved(
    door: Door, wiring: Wiring
) -> None:
    """A boot with a direction saved the wrong way: the first move reported after a step
    corrects it, and the save has it too."""
    _at(door, wiring, 0, wrong=True)
    m = door.mark()
    door.steps(1, wiring.up).received("OPENING")
    assert door.reversed == wiring.reverse, door.trace(m)
    assert _saved_reverse(door, m) == wiring.reverse, door.trace(m)


@SAVES_THE_DIRECTION
def test_direction_an_old_calibration_lacks_is_saved_once(
    door: Door, wiring: Wiring
) -> None:
    """A calibration saved before the direction was: the first reported move teaches and saves
    it, and the next one, the other way, saves nothing."""
    door.load(0, 100, wiring.at(0), True, True).received("CLOSED").wait(1000)
    m = door.mark()
    door.steps(2, wiring.up, 150).received("OPENING").steps(20, wiring.up, 150)
    assert _saved_reverse(door, m) == wiring.reverse, door.trace(m)
    door.steps(5, -wiring.up, 150).received("CLOSING").steps(5, -wiring.up, 150)
    assert len(door.since(m, "save")) == 1, door.trace(m)


@SAVES_THE_DIRECTION
def test_first_move_after_a_restart_shows_the_right_position(door: Door) -> None:
    """A reversed encoder whose direction was learned before the restart. The opener reports the
    first move before its first step, so nothing in that move has taught the direction yet."""
    wiring = Wiring(-1)
    door.calibrated(at=wiring.at(0), reverse=True)
    door.received("CLOSED").wait(1000)
    door.received("OPENING").wait(300).steps(20, wiring.up, 150)
    assert door.door_position == 0.2, door.trace()


def test_direction_switched_wrong_in_a_move_is_put_right_by_its_report(
    door: Door, wiring: Wiring
) -> None:
    """The switch works the state out again from the count: not a report from the opener, so the
    move's direction still counts as new when OPENING comes."""
    _at(door, wiring, 0)
    door.received("CLOSED").wait(12000).steps(2, wiring.up, 150)
    door.reverse(not wiring.reverse).recalculate()
    m = door.mark()
    door.received("OPENING")
    assert door.logs(LEARNED, m), door.trace(m)
    assert door.reversed == wiring.reverse


def test_closed_repeated_after_the_first_step_still_lets_the_move_teach(
    door: Door, wiring: Wiring
) -> None:
    """The opener is late: it still reports CLOSED when the door has already moved a step."""
    _at(door, wiring, 0, wrong=True)
    door.received("CLOSED").wait(1000).steps(1, wiring.up)
    door.received("CLOSED").wait(150).steps(1, wiring.up)
    door.received("OPENING")
    assert door.reversed == wiring.reverse, door.trace()
