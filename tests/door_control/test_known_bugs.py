"""Cases main gets wrong, written as the behaviour we want and marked as expected failures.

Each one is strict: when a fix makes it pass, pytest fails until the xfail marker is removed, so
a fix cannot land without the test that shows it; the fixed ones stay here without the marker.
Calibrated range 0 (CLOSED) to 100 (OPEN).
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
    # No expiry or other warning: the close waits for the door to stop, however long it coasts
    assert not [e for e in dc.since(m, "log") if e.text.startswith("W ")], dc.trace(m)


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
    # STOP from CLOSING toggles to OPENING and again to STOPPED; the move must wait through
    # OPENING and go out at STOPPED
    sp1.position(0.9).wait(600).opener("OPENING").wait(600).opener("STOPPED").wait(600)
    assert sp1.logs("Moving to position 0.90", m), sp1.trace(m)


@known_bug(
    "Security+ 1.0: a second Stop during the stop-from-closing reversal restarts the door"
)
def test_secplus1_second_stop_while_the_first_reverses(sp1: Door) -> None:
    sp1.opener("OPEN").close().wait(600).opener("CLOSING").wait(2000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING, then toggles again to stop; a Stop pressed at OPENING
    # is the same STOP, so it must not add a third toggle that restarts the door
    sp1.stop().wait(600).opener("OPENING").stop().wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


@known_bug(
    "A Close queued while opening is sent with no intended direction, so a wrong-way start is not corrected"
)
def test_close_queued_while_opening_catches_a_wrong_way_start(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(2500)
    assert dc.actions(m) == ["STOP", "CLOSE"], dc.trace(m)
    m2 = dc.mark()
    dc.steps(4, +1, 300)
    assert dc.logs("Wrong direction detected (wanted close, got opening)", m2), (
        dc.trace(m)
    )
    # The correction stops the door and sends the close again once it is at rest
    dc.wait(3000)
    assert dc.actions(m2) == ["STOP", "CLOSE"], dc.trace(m)


@known_bug(
    "A position move's timer still fires after a Close was queued, sending a second STOP"
)
def test_position_timer_does_not_stop_a_queued_close(dc: Door) -> None:
    """A Close shortly before a position move's timer: the timer must not send a second STOP."""
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    dc.position(0.5)
    dc.steps(45, +1, 100)
    dc.close().wait(3000)
    assert dc.actions(m) == ["OPEN", "STOP", "CLOSE"], dc.trace(m)


@known_bug("A Stop does not cancel the Close queued behind an earlier STOP")
def test_stop_cancels_the_close_queued_behind_a_stop(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(500).stop().wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug(
    "A Stop during a position move leaves its timer running, which sends a second STOP"
)
def test_stop_during_a_position_move_cancels_its_timer(dc: Door) -> None:
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    # The Stop lands 1.4 s before the timer is due, and STOPPED only 2 s after the last step
    dc.position(0.5).steps(13, +1, 300).stop().wait(8000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)


@known_bug(
    "A Close during a position close lets the timer stop the door short of closed"
)
def test_close_while_a_position_move_closes_goes_all_the_way(dc: Door) -> None:
    dc.calibrated(at=100).durations(10, 10)
    m = dc.mark()
    dc.position(0.5).steps(8, -1, 100)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.close()
    assert not dc.timer_pending("move_to_position"), dc.trace(m)
    dc.steps(92, -1, 100).wait(3000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


@known_bug("A position request does not replace a Close waiting for the door to stop")
def test_position_request_while_a_close_waits_replaces_it(dc: Door) -> None:
    dc.calibrated(at=20).durations(10, 10)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().position(0.5).wait(3000)
    assert dc.actions(m) == ["STOP", "OPEN"], dc.trace(m)
    assert dc.logs("Moving to position 0.50", m), dc.trace(m)


@known_bug("An Open while a STOP lands sends another pulse before the door is at rest")
def test_open_while_a_stop_lands_waits_for_the_door_to_stop(dc: Door) -> None:
    """The door is closing and a STOP is on its way: another pulse now could restart it."""
    dc.calibrated(at=80)
    dc.close().steps(6, -1, 300)
    m = dc.mark()
    dc.stop().wait(300).open()
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    dc.wait(3000)
    assert dc.actions(m) == ["STOP", "OPEN"], dc.trace(m)


@known_bug(
    "A position request during an early correction is sent before the correction's STOP lands"
)
def test_position_during_an_early_correction_waits_for_the_stop(dc: Door) -> None:
    """The state still reads STOPPED while the correction's STOP is on its way."""
    dc.calibrated(at=50).durations(10, 10)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(600)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.position(0.2)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc.trace(m)
    assert dc.logs("Moving to position 0.20", m), dc.trace(m)


@known_bug(
    "A Stop during an early correction is dropped as not moving, and the retry CLOSE still goes out"
)
def test_stop_during_an_early_correction_cancels_the_retry(dc: Door) -> None:
    """The state still reads STOPPED while the correction's STOP lands: a Stop replaces the retry."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(600)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.stop().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


@known_bug("A Stop between two steps during calibration is learned as an end")
def test_stop_between_steps_during_calibration_learns_no_end(dc: Door) -> None:
    """The Stop comes after the last step, as it usually does: the door halts on it."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(6, +1, 300).wait(200).stop().wait(3000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug("A Toggle between two steps during calibration is learned as an end")
def test_toggle_between_steps_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 300).wait(200).toggle().wait(3000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug("An Open to a door calibrating a close is learned as an end")
def test_open_while_calibrating_a_close_is_a_commanded_stop(dc: Door) -> None:
    """Any pulse to a moving door can stop it: where it then stops is not learned as an end."""
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(3, -1, 300).open().wait(100).steps(1, -1).wait(12000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.calibration == (0, 0, -4, False, False), dc.trace(m)


@known_bug("A dry contact calibration move reports no motion")
def test_calibration_move_reports_motion(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(8, -1, 300).wait(3000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)


@known_bug(
    "The stopped watchdog is a fixed 2 s, so a slow door is declared stopped between steps"
)
def test_first_step_after_boot_waits_the_longest_watchdog(dc: Door) -> None:
    """No step gap is known yet, so a slow door is not cut off before its second step."""
    dc.calibrated(at=50)
    dc.steps(1, +1).wait(9999)
    assert dc.timer_pending("encoder_stopped"), dc.trace()
    dc.wait(1)
    assert not dc.timer_pending("encoder_stopped"), dc.trace()


@known_bug(
    "The stopped watchdog is a fixed 2 s, so a slow door is declared stopped between steps"
)
def test_slow_door_stops_two_gaps_after_its_last_step(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(5, +1, 2500)
    last = dc.now
    dc.wait(6000)
    states = dc.since(kind="state")
    assert states and states[-1].t == last + 5000, dc.trace()
    # The next move starts from the learned gap
    m = dc.mark()
    dc.steps(1, +1).wait(4999)
    assert not dc.logs("Encoder stopped", m), dc.trace(m)
    dc.wait(1)
    assert dc.logs("Encoder stopped", m), dc.trace(m)


@known_bug(
    "The stopped watchdog is a fixed 2 s, so a slow door is declared stopped between steps"
)
def test_a_wobble_does_not_shorten_the_next_first_step(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(5, +1, 2500).wait(6000)
    # Two quick steps: one gap, not a move
    dc.steps(2, +1, 50).wait(6000)
    m = dc.mark()
    dc.steps(1, -1).wait(4999)
    assert not dc.logs("Encoder stopped", m), dc.trace(m)
    dc.wait(1)
    assert dc.logs("Encoder stopped", m), dc.trace(m)


@known_bug(
    "A Close while opening is dropped when the door opens all the way instead of stopping"
)
def test_close_while_opening_is_sent_if_the_door_opens_instead(sp2: Door) -> None:
    """The STOP did not land before the door reached the open end: it is at rest, so close it."""
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    # Through door_close(): without an obstruction sensor the opener may ignore CLOSE, so TOGGLE
    assert sp2.actions(m) == ["STOP", "TOGGLE"], sp2.trace(m)


@known_bug(
    "A Close while opening is dropped when the door opens all the way instead of stopping"
)
def test_close_while_opening_is_sent_as_close_with_an_obstruction_sensor(
    sp2: Door,
) -> None:
    sp2.obstruction_sensor().received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    assert sp2.actions(m) == ["STOP", "CLOSE"], sp2.trace(m)


@known_bug(
    "A Stop leaves the Open or Close intent set, so a wall restart the other way is corrected"
)
def test_stop_clears_the_intended_direction(dc: Door) -> None:
    """After a Stop, the wall button restarts the door the other way: no correction, no retry."""
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().wait(300).steps(4, +1, 300).wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


@known_bug(
    "A Toggle leaves the Open or Close intent set, so the opener reversing is corrected"
)
def test_toggle_clears_the_intended_direction(dc: Door) -> None:
    """A Toggle while closing leaves the direction to the opener: reversing is not corrected."""
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.toggle().wait(300).steps(4, +1, 300).wait(3000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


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


@known_bug(
    "A slow door's coasting step after a STOP falls outside the fixed 2 s window, so calibration learns an end"
)
def test_slow_door_coasting_after_a_stop_during_calibration_learns_no_end(
    dc: Door,
) -> None:
    """A slow opener's last step can come a full gap after the STOP: still a commanded stop."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(6, +1, 2500).stop().wait(2499).steps(1, +1).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug(
    "A Toggle between a slow door's steps during calibration is learned as an end"
)
def test_toggle_between_slow_steps_during_calibration_learns_no_end(dc: Door) -> None:
    """A slow opener is still moving 2.2 s after its last step: a Toggle then is a commanded stop."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 2500).wait(2200).toggle().wait(12000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)
