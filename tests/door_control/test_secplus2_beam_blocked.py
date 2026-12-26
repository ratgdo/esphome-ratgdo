"""Security+ 2.0 with the beam blocked: ratgdo does not stop a door on its way up for a Close or a
move to a position. The opener takes the STOP, then may refuse to close, and the door stays partway."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import CLOSE, OPEN, STOP, Door, press_packet, pressed

Command = Callable[[Door], Door]
STOP_PACKET = press_packet(STOP)


def to_20(door: Door) -> Door:
    return door.position(0.2)


def to_90(door: Door) -> Door:
    return door.position(0.9)


@pytest.fixture
def ready(sp2: Door) -> Door:
    return sp2.obstruction_sensor().durations(12, 12)


@pytest.fixture
def closed(ready: Door) -> Door:
    return ready.sp2_status("CLOSED")


@pytest.fixture
def opening(closed: Door) -> Door:
    """An Open from CLOSED, a third of the way up."""
    return closed.open().wait(300).sp2_status("OPENING").wait(4000)


moves = pytest.mark.parametrize("command", [Door.close, to_20, to_90])


@moves
def test_an_opening_door_is_not_stopped(opening: Door, command: Command) -> None:
    m = opening.pin(True).mark()
    command(opening).wait(8000).sp2_status("OPEN").wait(5000)
    assert pressed(opening, m) == [], opening.trace(m)


@moves
def test_an_open_not_reported_yet_is_not_stopped(
    closed: Door, command: Command
) -> None:
    """A move up sends the Open again while the door still reads CLOSED."""
    m = closed.pin(True).mark()
    command(closed.open().wait(300)).wait(1500)
    assert set(pressed(closed, m)) == {press_packet(OPEN)}, closed.trace(m)


def test_a_move_up_opens_fully_when_the_beam_is_blocked_on_the_way(
    closed: Door,
) -> None:
    m = closed.mark()
    closed.position(0.5).wait(300).sp2_status("OPENING").wait(2000).pin(True).wait(
        10000
    )
    assert pressed(closed, m) == [press_packet(OPEN)], closed.trace(m)


def test_an_earlier_moves_stop_is_called_off_with_the_refused_close(
    closed: Door,
) -> None:
    """The beam is clear again when that STOP is due."""
    m = closed.mark()
    closed.position(0.5).wait(300).sp2_status("OPENING").wait(2000)
    closed.pin(True).close().wait(500).pin(False).wait(8000)
    assert pressed(closed, m) == [press_packet(OPEN)], closed.trace(m)


def test_a_stop_from_the_user_goes_out(opening: Door) -> None:
    m = opening.pin(True).mark()
    opening.stop().wait(500)
    assert pressed(opening, m) == [STOP_PACKET], opening.trace(m)


@pytest.mark.parametrize("command", [Door.stop, to_20, to_90])
def test_a_closing_door_is_stopped(ready: Door, command: Command) -> None:
    ready.sp2_status("OPEN")
    ready.close().wait(300).sp2_status("CLOSING").wait(4000).pin(True)
    m = ready.mark()
    command(ready).wait(500)
    assert pressed(ready, m) == [STOP_PACKET], ready.trace(m)


@pytest.mark.parametrize("command", [Door.close, to_20])
def test_a_closing_door_whose_open_is_not_answered_is_stopped(
    ready: Door, command: Command
) -> None:
    """The opener may have ignored the Open: the door may still be closing."""
    ready.sp2_status("OPEN")
    ready.close().wait(300).sp2_status("CLOSING").wait(4000).pin(True).open().wait(500)
    m = ready.mark()
    command(ready).wait(500)
    assert pressed(ready, m) == [STOP_PACKET], ready.trace(m)


def test_a_close_not_reported_yet_is_stopped_for_a_move_up(ready: Door) -> None:
    """The door still reads STOPPED, but the Close went out: it may be closing onto the beam."""
    ready.sp2_status("OPENING").wait(5000).sp2_status("STOPPED")
    ready.close().wait(300).pin(True)
    m = ready.mark()
    ready.position(0.9).wait(500)
    assert pressed(ready, m) == [STOP_PACKET], ready.trace(m)
    ready.sp2_status("CLOSING").wait(300).sp2_status("STOPPED").wait(500)
    assert pressed(ready, m) == [STOP_PACKET, press_packet(OPEN)], ready.trace(m)


def test_a_move_down_is_stopped_where_asked(ready: Door) -> None:
    ready.sp2_status("OPEN")
    m = ready.mark()
    ready.position(0.5).wait(300).sp2_status("CLOSING").wait(2000).pin(True).wait(6000)
    assert pressed(ready, m) == [press_packet(CLOSE), STOP_PACKET], ready.trace(m)


def test_with_the_beam_clear_a_close_stops_the_opening_door(opening: Door) -> None:
    m = opening.pin(False).mark()
    opening.close().wait(500)
    assert pressed(opening, m) == [STOP_PACKET], opening.trace(m)


@pytest.mark.parametrize("rest", ["STOPPED", "OPEN"])
def test_a_close_behind_its_stop_goes_out_where_the_door_rests(
    opening: Door, rest: str
) -> None:
    """The door can reach OPEN before the STOP acts, so the log does not say that it stopped."""
    opening.pin(False).close().wait(500)
    m = opening.mark()
    opening.sp2_status(rest).wait(500)
    assert pressed(opening, m) == [press_packet(CLOSE)], opening.trace(m)
    assert opening.log_texts("sending CLOSE", m) == [
        "D Door came to rest, sending CLOSE"
    ]


def test_a_move_up_left_to_open_learns_the_open_end(sp2_enc: Door) -> None:
    """Its STOP never goes out, so where the door comes to rest is the end, two steps further on."""
    d = sp2_enc.obstruction_sensor().durations(12, 12).calibrated(opened=100)
    d.sp2_status("CLOSED").position(0.5).wait(300).sp2_status("OPENING")
    d.steps(20, 1, 120).pin(True).soft_stop_steps(82, 1).sp2_status("OPEN").wait(12000)
    assert d.state == "OPEN", d.trace()
    assert d.calibration[:2] == (0, 102), d.trace()
