"""Security+ 1.0 transmit queue across the millis() rollover, about every 49.7 days. A byte due
after the rollover has a small due time; it must still wait for its turn and its time, not sort
ahead of the bytes due before it or count as due at once.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door

DOOR_PRESS = "30"
DOOR_RELEASE = "31"
LOCK_PRESS = "34"
LOCK_RELEASE = "35"
QUERY_DOOR_STATUS = "38"
ROLLOVER = 2**32


def _sent(sp1: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """Each byte written to the bus since mark, with when it went out, from start, counted
    across the rollover."""
    return [((e.t - start) % ROLLOVER, e.text) for e in sp1.since(mark, "sent")]


def test_lock_release_due_before_the_rollover_waits_its_time(sp1: Door) -> None:
    """A lock toggle 5 s before the rollover: its release is due before it, 3.5 s after the
    press, and the run crosses the rollover after."""
    start = ROLLOVER - 5000
    sp1.set_now(start).light_off_and_locked()
    m = sp1.mark()
    sp1.toggle_lock().run(6000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


@pytest.mark.parametrize("before_rollover", [300, 3000])
def test_lock_release_due_after_the_rollover_waits_its_time(
    sp1: Door, before_rollover: int
) -> None:
    """A lock toggle shortly before the rollover: its release is due after it, and must still
    go out 3.5 s after the press, not with the next send."""
    start = ROLLOVER - before_rollover
    sp1.set_now(start).light_off_and_locked()
    m = sp1.mark()
    sp1.toggle_lock().run(6000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


def test_press_before_the_rollover_goes_ahead_of_a_release_due_after_it(
    sp1: Door,
) -> None:
    """The queue's order on its own: a lock release due after the rollover must not sort ahead
    of a door press due before it, or the press waits behind it for about 3 s. The lock still
    gets its release 3.5 s after its press."""
    start = ROLLOVER - 1000
    sp1.set_now(start).light_off_and_locked()
    m = sp1.mark()
    sp1.toggle_lock().run(600).toggle().run(4000)
    assert _sent(sp1, m, start) == [
        (0, LOCK_PRESS),
        (600, DOOR_PRESS),
        (1100, DOOR_RELEASE),
        (1301, QUERY_DOOR_STATUS),
        (3500, LOCK_RELEASE),
    ], sp1.trace(m)


def test_lock_release_due_exactly_at_the_rollover_waits_its_time(sp1: Door) -> None:
    """A lock press sent exactly 3.5 s before the rollover has its release due at 0, which
    must still mean 3.5 s later, not now."""
    start = ROLLOVER - 3500
    sp1.set_now(start).light_off_and_locked()
    m = sp1.mark()
    sp1.toggle_lock().run(5000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


@pytest.mark.parametrize("before_rollover", [200, 400])
def test_second_door_press_waits_for_the_release_across_the_rollover(
    sp1: Door, before_rollover: int
) -> None:
    """The clock wraps while the second press waits: it still goes out after the first one's
    release, not at once and not a full clock turn later."""
    start = ROLLOVER - before_rollover
    sp1.set_now(start)
    m = sp1.mark()
    sp1.toggle().run(100).toggle().run(3000)
    door = [(t, b) for t, b in _sent(sp1, m, start) if b != QUERY_DOOR_STATUS]
    assert [b for _, b in door] == [DOOR_PRESS, DOOR_RELEASE] * 2, sp1.trace(m)
    assert [t for t, _ in door[:3]] == [0, 500, 701], sp1.trace(m)


def test_second_lock_press_waits_for_the_release_across_the_rollover(sp1: Door) -> None:
    """As above for the lock, whose release comes 3.5 s after the press."""
    start = ROLLOVER - 2000
    sp1.set_now(start).light_off_and_locked()
    m = sp1.mark()
    sp1.toggle_lock().run(300).toggle_lock().run(9000)
    assert _sent(sp1, m, start) == [
        (0, LOCK_PRESS),
        (3500, LOCK_RELEASE),
        (3701, LOCK_PRESS),
        (7201, LOCK_RELEASE),
    ], sp1.trace(m)
