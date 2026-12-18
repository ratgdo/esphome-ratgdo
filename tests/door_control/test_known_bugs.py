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
    "#314: a position request a hair from the current one sends a move and a STOP too soon to land"
)
def test_position_request_at_the_current_position_does_not_move(sp2: Door) -> None:
    """After a move to 50%, the estimate is 0.51; asking for 50% again is a 0.1 s move, so the STOP
    goes out 99 ms after the CLOSE, before even the CLOSE's release packet. The opener misses the
    STOP and the door runs all the way to the end.
    """
    sp2.durations(10, 10).received("CLOSED")
    sp2.position(0.5).received("OPENING").wait(5100).received("STOPPED").wait(500)
    if sp2.door_position == 0.5:
        # Not an AssertionError, so the expected failure cannot hide a setup that lost the offset
        pytest.fail("setup no longer leaves the estimate off 0.50")
    m = sp2.mark()
    sp2.position(0.5).wait(3000)
    assert sp2.actions(m) == [], sp2.trace(m)


@known_bug(
    "Auto-calibration compares a CLOSING report against the opening direction still latched"
)
def test_encoder_direction_waits_for_the_new_move_to_latch(sp2_enc: Door) -> None:
    """The first closing step after an opening move does not flip the travel latch yet: a CLOSING
    report then must not compare against the opening direction it still holds.
    """
    d = sp2_enc.calibrated(at=50)
    d.received("STOPPED").received("OPENING").steps(5, +1, 300).received("STOPPED")
    d.wait(1000)
    m = d.mark()
    d.steps(1, -1).received("CLOSING")
    assert not d.reversed, d.trace(m)
    assert not d.logs("Auto-calibrated encoder direction", m), d.trace(m)


@known_bug(
    "A delayed Toggle during calibration learns where the door stops on it as an end"
)
def test_delayed_toggle_during_calibration_learns_no_end(dc_delay: Door) -> None:
    """With a closing delay the pulse goes out 5 s after the Toggle; the door stopping on it is a
    commanded stop, not an end.
    """
    d = dc_delay.load(0, 0, 0, True, False)
    d.closing_delay(5)
    m = d.mark()
    # The last step lands 4.5 s after the Toggle and the delayed pulse goes out at 5 s, right after
    # it: the door stops on the pulse. Not an AssertionError, so the expected failure on main cannot
    # hide a setup where the pulse no longer follows the last step
    d.steps(6, +1, 300).toggle().steps(16, +1, 300)
    last = d.now
    d.wait(500)
    pulses = d.since(m, kind="action")
    if [e.text for e in pulses] != ["TOGGLE"] or not last < pulses[0].t <= last + 500:
        pytest.fail("setup: the delayed pulse must go out right after the last step")
    d.wait(3000)
    assert d.actions(m) == ["TOGGLE"], d.trace(m)
    assert d.calibration[4] is False, d.trace(m)


@known_bug(
    "A soft stop's last slow step outlasts the fixed 2 s watchdog: the door stops early and learns the wrong end"
)
def test_soft_stop_slowing_near_the_end_is_one_move(dc: Door) -> None:
    """Openers slow down near the limit to close quietly: the growing step gaps stay one move."""
    dc.calibrated(at=66)
    m = dc.mark()
    dc.close().steps(60, -1, 150)
    for gap in (300, 500, 800, 1300, 2000, 2600):
        dc.wait(gap - 1).steps(1, -1)
    dc.wait(6000)
    assert len(dc.logs("Encoder stopped", m)) == 1, dc.trace(m)
    assert dc.calibration[0] == 0, dc.trace(m)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)
