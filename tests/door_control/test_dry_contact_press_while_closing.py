"""Dry contact without an encoder, with Press while closing at Stops: on such an opener an Open takes a press
that stops the closing door and one that opens it. test_dry_contact.py has the other two options."""

from __future__ import annotations

import pytest

from .door import Door, known_bug, opener_presses
from .test_dry_contact_presses import FULL_CLOSE_MS, NEXT_PRESS_MS, single_button_opener

# A press of the one button, until the door counts as at rest
SETTLE_MS = 2000


@pytest.fixture
def door(dry: Door) -> Door:
    return dry.durations(10, 10).press_while_closing("Stops")


def opening(door: Door) -> Door:
    return door.close_limit(True).close_limit(False).wait(3000)


def closing(door: Door) -> Door:
    return door.open_limit(True).open_limit(False).wait(3000)


def test_an_open_while_closing_stops_the_door_then_opens_it(door: Door) -> None:
    closing(door)
    m, start = door.mark(), door.now
    door.open().wait(5000)
    presses = opener_presses(door, m)
    assert presses == [start, start + SETTLE_MS], door.trace(m)
    assert door.states(m) == ["STOPPED", "OPENING"], door.trace(m)
    # The opener's side: the press at 0 sent it down from the open end
    moves = single_button_opener([0, *presses], until=30_000, position=1.0)
    assert [state for _, state in moves] == ["CLOSING", "STOPPED", "OPENING", "OPEN"]


def test_an_open_after_a_stop_on_the_way_up_is_three_presses(door: Door) -> None:
    opening(door).stop().wait(3000)
    m, start = door.mark(), door.now
    door.open().wait(6000)
    presses = opener_presses(door, m)
    second = start + NEXT_PRESS_MS
    assert presses == [start, second, second + SETTLE_MS], door.trace(m)
    assert door.states(m) == ["CLOSING", "STOPPED", "OPENING"], door.trace(m)
    assert not [e for e in door.since(m, "log") if e.text.startswith("W ")]
    moves = single_button_opener(presses, until=30_000, position=0.3, last_up=True)
    assert [state for _, state in moves] == ["CLOSING", "STOPPED", "OPENING", "OPEN"]


def test_an_open_right_after_a_close_from_open_opens_the_door_again(door: Door) -> None:
    """The open limit's switch releases only after the Open's first press."""
    door.obstruction_sensor().open_limit(True).wait(3000)
    m = door.mark()
    door.close().wait(1000).open().wait(200).open_limit(False).wait(5000)
    assert door.actions(m) == ["CLOSE", "OPEN", "OPEN"], door.trace(m)
    assert door.state == "OPENING", door.trace(m)


def test_an_open_that_meets_the_closed_end_opens_from_there(door: Door) -> None:
    closing(door)
    m = door.mark()
    door.open().wait(500).close_limit(True).wait(5000)
    assert len(opener_presses(door, m)) == 2, door.trace(m)
    assert door.states(m)[0] == "CLOSED", door.trace(m)


@known_bug("The first press opens the door and the second stops it")
def test_an_open_just_after_the_door_closed_opens_it(door: Door) -> None:
    """The door is at its limit 9.5 s into the move. The switch, which the board YAMLs filter for
    500 ms, would report it at 10 s, but the press at 9.7 s sends the door off again.
    """
    closing(door).wait(6700)  # 9.7 s into the move
    m = door.mark()
    door.open().wait(5000)
    presses = opener_presses(door, m)
    moves = single_button_opener(presses, until=door.now + FULL_CLOSE_MS, position=0.0)
    assert moves[-1][1] == "OPEN", door.trace(m)


def test_a_stop_calls_off_the_second_press(door: Door) -> None:
    closing(door)
    m = door.mark()
    door.open().wait(1000).stop().wait(5000)
    assert door.actions(m) == ["OPEN"], door.trace(m)
    assert door.state == "STOPPED", door.trace(m)


def test_a_toggle_while_closing_only_stops_the_door(door: Door) -> None:
    closing(door)
    m = door.mark()
    door.toggle().wait(5000)
    assert door.actions(m) == ["TOGGLE"], door.trace(m)
    assert door.state == "STOPPED", door.trace(m)


def test_an_open_onto_a_blocked_beam_stops_and_opens_the_door(door: Door) -> None:
    """Both presses lead away from the beam."""
    closing(door.obstruction_sensor())
    m = door.mark()
    door.open().wait(1000).pin(True).wait(5000)
    assert door.actions(m) == ["OPEN", "OPEN"], door.trace(m)
    assert door.state == "OPENING", door.trace(m)


def test_an_open_output_opens_the_closing_door_at_once(door: Door) -> None:
    closing(door.discrete_pins())
    m = door.mark()
    door.open().wait(5000)
    assert door.actions(m) == ["OPEN"], door.trace(m)
    assert door.states(m) == ["OPENING"], door.trace(m)
