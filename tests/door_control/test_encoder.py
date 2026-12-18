"""Encoder handling on dry contact boards: calibration, end detection and wobble.

The calibrated range in these tests is 0 (CLOSED) to 100 (OPEN), Encoder Reverse off, so an open
step is +1. The stopped watchdog is 2 s after the last step. Tests marked known_bug are cases main
gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door, known_bug


def test_boot_restores_state_from_calibration(dc: Door) -> None:
    assert dc.calibrated(at=0).state == "CLOSED"


def test_boot_at_open_end(dc: Door) -> None:
    dc.calibrated(at=100)
    assert dc.state == "OPEN"
    assert dc.door_position == 1.0


def test_boot_mid_travel_is_stopped(dc: Door) -> None:
    dc.calibrated(at=40)
    assert dc.state == "STOPPED"
    assert dc.door_position == 0.4


def test_boot_within_one_step_of_an_end_is_that_end(dc: Door) -> None:
    assert dc.calibrated(at=1).state == "CLOSED"


def test_full_open_and_close(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.open().steps(100, +1, 30).wait(3000)
    assert dc.actions(m) == ["OPEN"]
    assert dc.states(m) == ["OPENING", "OPEN"], dc.trace(m)
    m = dc.mark()
    dc.close().steps(100, -1, 30).wait(3000)
    # no obstruction sensor: Close goes out as a toggle
    assert dc.actions(m) == ["TOGGLE"]
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)


def test_stop_reported_two_seconds_after_the_last_step(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(10, +1, 300)
    last = dc.now
    dc.wait(1999)
    assert dc.state == "OPENING"
    dc.wait(1)
    assert dc.state == "STOPPED"
    assert dc.since(kind="state")[-1].t == last + 2000
    assert dc.door_position == 0.1


def test_motion_is_reported_once_it_has_lasted_half_a_second(dc: Door) -> None:
    """The protocol state on dry contact is what boot derived, so encoder motion needs 500 ms."""
    dc.calibrated(at=0)
    m = dc.mark()
    dc.steps(2, +1, 300)
    assert dc.state == "CLOSED"
    dc.wait(300).steps(1, +1)
    assert dc.states(m) == ["OPENING"]
    assert dc.manually_operated


def test_closed_end_snaps_within_one_step(dc: Door) -> None:
    dc.calibrated(at=10)
    m = dc.mark()
    dc.steps(9, -1, 300).wait(3000)
    assert dc.state == "CLOSED"
    assert dc.calibration[:3] == (1, 100, 1)
    assert dc.logs("CLOSED boundary snapped to 1", m)


def test_stop_past_the_closed_end_widens_it(dc: Door) -> None:
    dc.calibrated(at=10)
    m = dc.mark()
    dc.steps(12, -1, 300).wait(3000)
    assert dc.state == "CLOSED"
    assert dc.calibration[:3] == (-2, 100, -2)
    assert dc.logs("CLOSED boundary extended to -2", m)
    assert dc.since(m, "save")[-1].text.startswith("min=-2 max=100 last=-2")


def test_open_end_snaps_and_extends(dc: Door) -> None:
    dc.calibrated(at=90)
    dc.steps(13, +1, 300).wait(3000)
    assert dc.state == "OPEN"
    assert dc.calibration[:3] == (0, 103, 103)


def test_one_step_wobble_at_closed_stays_closed(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    # Long enough for any stopped watchdog to fire
    dc.steps(1, +1).wait(300).steps(1, -1).wait(12000)
    assert dc.state == "CLOSED"
    assert dc.states(m) == []
    # So Close is not sent to the closed door as a toggle
    dc.close()
    assert dc.actions(m) == []


def test_one_step_away_from_closed_stays_closed(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.steps(1, +1).wait(3000)
    assert dc.state == "CLOSED"


def test_reverse_encoder_swaps_the_ends(dc: Door) -> None:
    dc.reverse()
    dc.calibrated(at=0)
    assert dc.state == "OPEN"
    m = dc.mark()
    dc.close().steps(100, +1, 30).wait(3000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)


def test_calibration_learns_the_first_end_seen(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(8, -1, 300).wait(3000)
    assert dc.calibration == (-8, 0, -8, True, False)
    assert dc.logs("initial lower(min) boundary set to -8", m)
    dc.steps(8, +1, 300).wait(3000)
    assert dc.calibration == (-8, 0, 0, True, True)
    assert dc.logs("initial upper(max) boundary set to 0", m)


def test_calibration_learns_the_end_after_a_wall_restart(dc: Door) -> None:
    """A toggle stops the door mid travel, the wall button restarts it before it settles."""
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(5, -1, 300).toggle().wait(1000)
    dc.steps(10, -1, 300).wait(3000)
    assert dc.calibration == (-15, 0, -15, True, False), dc.trace(m)


def test_calibration_learns_the_end_after_a_reversal(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(5, -1, 300).toggle().wait(600)
    dc.steps(10, +1, 300).wait(3000)
    assert dc.calibration == (0, 5, 5, False, True), dc.trace(m)


def test_calibration_reset_clears_and_saves(dc: Door) -> None:
    dc.calibrated(at=40)
    m = dc.mark()
    dc.reset_calibration()
    assert dc.calibration == (0, 0, 0, False, False)
    assert dc.since(m, "save")[-1].text == "min=0 max=0 last=0 min_cal=0 max_cal=0"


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
    "A slow door's coasting step after a STOP comes after the fixed 2 s watchdog has learned the end"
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
    "The fixed 2 s watchdog learns an end between a slow door's steps, before a Toggle there counts"
)
def test_toggle_between_slow_steps_during_calibration_learns_no_end(dc: Door) -> None:
    """A slow opener is still moving 2.2 s after its last step: a Toggle then is a commanded stop."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 2500).wait(2200).toggle().wait(12000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_two_steps_against_the_travel_are_a_wobble(dc: Door) -> None:
    """Fewer than three steps against the travel direction are noise: the door still reads OPENING."""
    dc.calibrated(at=0)
    m = dc.mark()
    dc.open().steps(20, +1, 150).wait(150).steps(2, -1, 150).wait(150)
    dc.steps(10, +1, 150)
    assert dc.states(m) == ["OPENING"], dc.trace(m)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)


def test_three_steps_against_the_travel_are_a_reversal(dc: Door) -> None:
    """Three steps in a row the other way are a real reversal, as from the wall button."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.steps(10, +1, 150).wait(150).steps(3, -1, 150)
    assert dc.states(m) == ["OPENING", "CLOSING"], dc.trace(m)


def test_calibration_moves_the_first_end_when_seen_again(dc: Door) -> None:
    """Before the other end is learned, a stop further the same way moves the learned end."""
    dc.load(0, 0, 0, False, False)
    dc.steps(5, -1, 300).wait(12000)
    assert dc.calibration == (-5, 0, -5, True, False), dc.trace()
    m = dc.mark()
    dc.steps(5, -1, 300).wait(12000)
    assert dc.calibration == (-10, 0, -10, True, False), dc.trace(m)
    assert dc.since(m, "save")[-1].text.startswith("min=-10 max=0 last=-10"), dc.trace(
        m
    )


def test_reverse_encoder_boot_mid_travel(dc: Door) -> None:
    """#740: with Encoder Reverse the high count is closed, so 40 of 0..100 is 60 % open."""
    dc.reverse()
    dc.calibrated(at=40)
    assert dc.state == "STOPPED"
    assert dc.door_position == 0.6
    dc.calibrated(at=100)
    assert dc.state == "CLOSED"
    assert dc.door_position == 0.0


def test_reverse_encoder_stop_past_the_closed_end_widens_it(dc: Door) -> None:
    """#644: with Encoder Reverse the closed end is the high count, so a close past it raises max."""
    dc.reverse()
    dc.calibrated(at=90)
    m = dc.mark()
    dc.steps(13, +1, 300).wait(12000)
    assert dc.state == "CLOSED", dc.trace(m)
    assert dc.calibration[:3] == (0, 103, 103), dc.trace(m)
    assert dc.since(m, "save")[-1].text.startswith("min=0 max=103 last=103"), dc.trace(
        m
    )


def test_reverse_encoder_stop_past_the_open_end_widens_it(dc: Door) -> None:
    dc.reverse()
    dc.calibrated(at=10)
    m = dc.mark()
    dc.steps(12, -1, 300).wait(12000)
    assert dc.state == "OPEN", dc.trace(m)
    assert dc.calibration[:3] == (-2, 100, -2), dc.trace(m)


def test_position_follows_the_encoder_not_the_clock(dc: Door) -> None:
    """With an encoder the position comes from the steps, not from the learned duration."""
    dc.calibrated(at=0).durations(10, 10)
    dc.open().steps(10, +1, 1000)
    assert dc.door_position == 0.1, dc.trace()


def test_unanswered_open_is_not_assumed_open(dc: Door) -> None:
    """The door never moves after Open: no step, so it is still closed when the query timer fires."""
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    dc.open().wait(20000)
    assert dc.state == "CLOSED", dc.trace(m)
    assert dc.states(m) == [], dc.trace(m)
    assert len(dc.since(m, "query_status")) == 1, dc.trace(m)  # asks instead


def test_unanswered_close_is_not_assumed_closed(dc: Door) -> None:
    dc.obstruction_sensor().calibrated(at=100).durations(10, 10)
    m = dc.mark()
    dc.close().wait(20000)
    assert dc.state == "OPEN", dc.trace(m)
    assert dc.states(m) == [], dc.trace(m)
    assert len(dc.since(m, "query_status")) == 1, dc.trace(m)
