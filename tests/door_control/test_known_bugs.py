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


@known_bug("#732: the 2 s stopped watchdog splits a slow move")
def test_slow_opener_is_one_move(dc: Door) -> None:
    """A slow jackshaft opener steps every 2.5 s; the door is moving the whole time."""
    dc.calibrated(at=0)
    m = dc.mark()
    dc.open().steps(7, +1, 2500)
    assert not dc.logs("Encoder stopped", m), dc.trace(m)
    assert dc.state == "OPENING"
    dc.wait(10000)
    assert dc.state == "STOPPED"


@known_bug("#744: the end state is dropped after a recalibration")
def test_recalibration_reports_the_closed_end(dc: Door) -> None:
    dc.calibrated(at=100)
    dc.reset_calibration()
    m = dc.mark()
    dc.steps(8, -1, 300).wait(3000)
    assert dc.logs("initial lower(min) boundary", m)
    assert dc.state == "CLOSED", dc.trace(m)


@known_bug("#744: a short move to an end is not reported")
def test_short_move_to_the_closed_end_reports_closed(dc: Door) -> None:
    dc.calibrated(at=8, closed=0, opened=8)
    dc.received("OPEN")  # the state boot or a missed report left behind
    m = dc.mark()
    dc.steps(8, -1, 20).wait(3000)
    assert dc.state == "CLOSED", dc.trace(m)


@known_bug("#729: an ignored Close leaves a stale close intent")
def test_ignored_close_does_not_fight_a_wall_button_open(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.close().wait(5000)
    assert dc.actions(m) == []
    dc.steps(6, +1, 300).wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


@known_bug("a second STOP pulse restarts a single-button opener")
def test_second_stop_is_not_sent_while_the_first_lands(dc: Door) -> None:
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().wait(1000).stop().wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.state == "STOPPED"


@known_bug("the queued close expires while a coasting door stops")
def test_close_while_opening_survives_a_coasting_stop(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().steps(3, +1, 300).wait(4000)
    assert dc.actions(m) == ["STOP", "CLOSE"], dc.trace(m)
    assert not dc.logs("Door state callback expired", m)


@known_bug("a Toggle mid-calibration is learned as the open end")
def test_toggle_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 300).toggle().steps(2, +1, 300).wait(3000)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED"


@known_bug("a Stop mid-calibration is learned as the open end")
def test_stop_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(6, +1, 300).stop().wait(3000)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED"


@known_bug("the learned duration includes the 2 s the stopped watchdog waits")
def test_learned_duration_is_the_travel_time(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(100, +1, 100).wait(3000)
    # The door moves from the first step (1000) to the last (10900). Main only reports OPENING at
    # 1600, after half a second of motion, so a fix may time from either point.
    assert 9.3 <= round(dc.duration(), 1) <= 9.9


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
    "Security+ 1.0: a position move while closing waits for STOPPED, but the stop reverses"
)
def test_secplus1_position_while_closing_resumes(sp1: Door) -> None:
    sp1.durations(10, 10).opener("OPEN").close().wait(600).opener("CLOSING")
    sp1.wait(3000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING and again to STOPPED; DoorControl's callback only
    # waits for the next state, which is OPENING, so the move to 0.9 is never sent
    sp1.position(0.9).wait(600).opener("OPENING").wait(600).opener("STOPPED").wait(600)
    assert sp1.logs("Moving to position 0.90", m), sp1.trace(m)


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
