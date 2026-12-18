"""Cases main gets wrong, written as the behaviour we want and marked as expected failures.

Each one is strict: when a fix makes it pass, pytest fails until the xfail marker is removed, so
a fix cannot land without the test that shows it. Calibrated range 0 (CLOSED) to 100 (OPEN).
"""

from __future__ import annotations

import pytest

from .door import Door


def known_bug(reason: str) -> pytest.MarkDecorator:
    # raises: a harness error (a missing symbol, a renamed state) must not count as the bug
    return pytest.mark.xfail(strict=True, raises=AssertionError, reason=reason)


@known_bug("Security+ 1.0: a later command does not cancel a running toggle sequence")
def test_secplus1_close_cancels_the_open_sequence(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    # Open from STOPPED toggles at CLOSING and again at STOPPED. A Close at CLOSING sends nothing
    # (the door is already closing), so the toggle the Open still had queued for STOPPED is stale
    sp1.open().wait(600).opener("CLOSING").close()
    assert sp1.toggles(m) == 2
    sp1.wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


@known_bug(
    "Security+ 1.0: a second Stop during the stop-from-closing reversal restarts the door"
)
def test_secplus1_second_stop_while_the_first_reverses(sp1: Door) -> None:
    sp1.opener("OPEN").close().wait(600).opener("CLOSING").wait(2000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING, then toggles again to stop; a Stop pressed at OPENING
    # sends a third toggle on top of the sequence's second
    sp1.stop().wait(600).opener("OPENING").stop().wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)
