"""Security+ 1.0 transmit queue across the millis() rollover, about every 49.7 days. A byte due
after the rollover has a small due time; it must still wait for its turn and its time, not sort
ahead of the bytes due before it or count as due at once.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door, known_bug

LOCK_PRESS = "34"
LOCK_RELEASE = "35"
ROLLOVER = 2**32


def _sent(sp1: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """Each byte written to the bus since mark, with when it went out, from start, counted
    across the rollover."""
    return [((e.t - start) % ROLLOVER, e.text) for e in sp1.since(mark, "sent")]


def test_lock_release_due_before_the_rollover_waits_its_time(sp1: Door) -> None:
    """A lock toggle 5 s before the rollover: its release is due before it, 3.5 s after the
    press, and the run crosses the rollover after."""
    start = ROLLOVER - 5000
    sp1.set_now(start)
    m = sp1.mark()
    sp1.toggle_lock().run(6000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


@known_bug(
    "the due time compares unsigned: a release due after the rollover counts as due at once"
)
@pytest.mark.parametrize("before_rollover", [300, 3000])
def test_lock_release_due_after_the_rollover_waits_its_time(
    sp1: Door, before_rollover: int
) -> None:
    """A lock toggle shortly before the rollover: its release is due after it, and must still
    go out 3.5 s after the press, not with the next send."""
    start = ROLLOVER - before_rollover
    sp1.set_now(start)
    m = sp1.mark()
    sp1.toggle_lock().run(6000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)
