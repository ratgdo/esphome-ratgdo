"""Security+ 1.0 press and release order on the bus. Every press ratgdo sends needs its release
before the next press, or the opener reads press, press, release as one long press and the second
command is lost.

Secplus1Transmit keeps the bytes to send in pending_tx_, a priority queue ordered only by due time
(FirstToSend), and loop() sends the earliest due byte more than 200 ms after the last one. A press
is queued due now; its release is queued when the press goes out (enqueue_command_pair()), due
500 ms later for the door and 3500 ms later for the lock. run() drives that real queue and loop().

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door, known_bug

DOOR_PRESS = "30"
DOOR_RELEASE = "31"
LOCK_PRESS = "34"
LOCK_RELEASE = "35"
QUERY_DOOR_STATUS = "38"


def _sent(sp1: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """Each byte written to the bus since mark, with when it went out, from start."""
    return [(e.t - start, e.text) for e in sp1.since(mark, "sent")]


def _presses(sp1: Door, mark: int) -> list[str]:
    """The press and release bytes written since mark, without the status queries."""
    return [b for b in sp1.sent(mark) if b != QUERY_DOOR_STATUS]


def test_door_toggle_is_press_release_then_status_query(sp1: Door) -> None:
    """A single toggle: the press at once, its release 500 ms later, and the status query
    Secplus1Door queues for 600 ms once more than 200 ms have passed after the release."""
    sp1.opener("CLOSED")
    start = sp1.now
    m = sp1.mark()
    sp1.toggle().run(3000)
    assert _sent(sp1, m, start) == [
        (0, DOOR_PRESS),
        (500, DOOR_RELEASE),
        (701, QUERY_DOOR_STATUS),
    ], sp1.trace(m)


def test_lock_toggle_is_press_then_release(sp1: Door) -> None:
    """A lock toggle: the press at once, its release 3.5 s later."""
    start = sp1.now
    m = sp1.mark()
    sp1.toggle_lock().run(5000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


@known_bug(
    "pending_tx_ orders by due time only: the second press is due before the first release"
)
@pytest.mark.parametrize("second_after", [100, 300])
def test_second_door_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second toggle while the first press's release waits must go out after that release."""
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.toggle().run(second_after).toggle().run(5000)
    assert _presses(sp1, m) == [
        DOOR_PRESS,
        DOOR_RELEASE,
        DOOR_PRESS,
        DOOR_RELEASE,
    ], sp1.trace(m)


@known_bug(
    "pending_tx_ orders by due time only: the second press is due before the first release"
)
@pytest.mark.parametrize("second_after", [100, 300])
def test_second_lock_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second lock toggle while the first press's release waits must go out after that
    release."""
    m = sp1.mark()
    sp1.toggle_lock().run(second_after).toggle_lock().run(10000)
    assert _presses(sp1, m) == [
        LOCK_PRESS,
        LOCK_RELEASE,
        LOCK_PRESS,
        LOCK_RELEASE,
    ], sp1.trace(m)
