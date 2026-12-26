"""Dry contact with an encoder: door commands right after a press that starts the door, before the
encoder has shown it move."""

from __future__ import annotations

import pytest

from .door import Door, known_bug

NOT_MOVING = "a door the encoder has not shown moving yet counts as at rest"

STARTS = [
    pytest.param(0, "open", id="open_from_closed"),
    pytest.param(0, "toggle", id="toggle_from_closed"),
    pytest.param(100, "close", id="close_from_open"),
    pytest.param(100, "toggle", id="toggle_from_open"),
    pytest.param(50, "open", id="open_from_partway"),
    pytest.param(50, "close", id="close_from_partway"),
    pytest.param(50, "toggle", id="toggle_from_partway"),
]
PRESSED_AGAIN = [
    pytest.param(0, "open", id="open_from_closed"),
    pytest.param(100, "close", id="close_from_open"),
    pytest.param(50, "open", id="open_from_partway"),
    pytest.param(50, "close", id="close_from_partway"),
]


@known_bug(NOT_MOVING)
@pytest.mark.parametrize("delay_ms", [20, 700, 1900])
@pytest.mark.parametrize(("at", "command"), STARTS)
def test_stop_right_after_a_press_goes_out(
    dc: Door, at: int, command: str, delay_ms: int
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(delay_ms).stop().wait(1000)
    assert dc.actions(m)[1:] == ["STOP"], dc.trace(m)


@known_bug(NOT_MOVING)
def test_stop_before_the_first_step_stops_the_door(dc: Door) -> None:
    """The door starts 500 ms after the press and coasts to rest after the Stop's."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(100).stop().wait(400).steps(4, +1, 120).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug(NOT_MOVING)
@pytest.mark.parametrize(("at", "command"), PRESSED_AGAIN)
def test_same_command_again_does_not_stop_the_door(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(700)
    getattr(dc, command)()
    dc.wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)


@pytest.mark.parametrize(("at", "command"), PRESSED_AGAIN)
def test_same_command_goes_out_again_after_a_missed_press(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(2100)
    getattr(dc, command)()
    dc.wait(1000)
    assert len(dc.actions(m)) == 2, dc.trace(m)


@pytest.mark.parametrize(("at", "command"), STARTS)
def test_late_stop_after_a_missed_press_does_not_start_the_door(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(2100).stop().wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)


@known_bug(NOT_MOVING)
@pytest.mark.parametrize("at", [0, 50])
def test_close_right_after_an_open_stops_the_door_first(dc: Door, at: int) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    dc.open().wait(700).close().wait(300).steps(5, +1, 120).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)


@known_bug(NOT_MOVING)
def test_open_right_after_a_close_from_open_goes_out(dc: Door) -> None:
    dc.calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).open().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "OPEN"], dc.trace(m)


@known_bug(NOT_MOVING)
def test_move_to_a_position_right_after_an_open_stops_the_door_first(dc: Door) -> None:
    """Not a second Open, which would stop the door with nothing to start it again."""
    dc.durations(10, 10).calibrated(at=20)
    m = dc.mark()
    dc.open().wait(700).position(0.6).wait(300).steps(5, +1, 120).wait(5000)
    assert dc.actions(m)[:3] == ["OPEN", "STOP", "OPEN"], dc.trace(m)


@known_bug(NOT_MOVING)
def test_toggle_right_after_a_close_stops_the_door_for_a_blocked_beam(dc: Door) -> None:
    """The door closes from OPEN onto whatever blocks the beam."""
    dc.obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).pin(True).wait(300).toggle().wait(1000)
    assert dc.actions(m) == ["CLOSE", "TOGGLE"], dc.trace(m)


@known_bug(NOT_MOVING)
@pytest.mark.parametrize("at", [0, 50])
def test_move_to_a_position_goes_out_for_a_door_stopped_before_its_first_step(
    dc: Door, at: int
) -> None:
    """The opener takes the Open and the Stop before the door moves, so the encoder shows no stop: the
    move goes out once the wait for one ends."""
    dc.durations(10, 10).calibrated(at=at)
    m = dc.mark()
    dc.open().wait(200).position(0.7).wait(13_000)
    assert dc.actions(m)[:3] == ["OPEN", "STOP", "OPEN"], dc.trace(m)


@known_bug(NOT_MOVING)
def test_close_after_an_open_goes_out_for_a_door_that_never_moved(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(200).close().wait(13_000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)
