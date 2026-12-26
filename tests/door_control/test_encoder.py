"""Encoder handling: calibration, end detection and wobble, on dry contact boards unless a test names
Security+.

The calibrated range in these tests is 0 (CLOSED) to 100 (OPEN), Encoder Reverse off, so an open
step is +1. The stopped watchdog is 2 s after the last step. Tests marked known_bug are cases main
gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from typing import NamedTuple

import pytest

from .door import (
    END_STEPS,
    PRESS_MS,
    PRESS_RELEASE_MS,
    SOFT_STOP_GAPS,
    Door,
    EndStep,
    known_bug,
    saved_calibration,
    set_up,
)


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


class Counted(NamedTuple):
    """Where a saved count puts the door between the ends 10 and 110. Within a step of an end it is
    at that end."""

    at: int
    reverse: bool
    state: str
    position: float


COUNTED = [
    pytest.param(Counted(10, False, "CLOSED", 0.0), id="min"),
    pytest.param(Counted(11, False, "CLOSED", 0.0), id="min+1"),
    pytest.param(Counted(12, False, "STOPPED", 0.02), id="min+2"),
    pytest.param(Counted(35, False, "STOPPED", 0.25), id="quarter"),
    pytest.param(Counted(108, False, "STOPPED", 0.98), id="max-2"),
    pytest.param(Counted(109, False, "OPEN", 1.0), id="max-1"),
    pytest.param(Counted(110, False, "OPEN", 1.0), id="max"),
    pytest.param(Counted(10, True, "OPEN", 1.0), id="reversed-min"),
    pytest.param(Counted(11, True, "OPEN", 1.0), id="reversed-min+1"),
    pytest.param(Counted(12, True, "STOPPED", 0.98), id="reversed-min+2"),
    pytest.param(Counted(35, True, "STOPPED", 0.75), id="reversed-quarter"),
    pytest.param(Counted(108, True, "STOPPED", 0.02), id="reversed-max-2"),
    pytest.param(Counted(109, True, "CLOSED", 0.0), id="reversed-max-1"),
    pytest.param(Counted(110, True, "CLOSED", 0.0), id="reversed-max"),
]


@pytest.mark.parametrize("case", COUNTED)
def test_a_loaded_calibration_puts_the_door_where_the_count_is(
    dc: Door, case: Counted
) -> None:
    dc.reverse(case.reverse).load(10, 110, case.at, True, True)
    assert dc.state == case.state, dc.trace()
    assert dc.door_position == case.position


@pytest.mark.parametrize("reverse", [False, True])
def test_within_a_step_of_both_ends_is_closed(dc: Door, reverse: bool) -> None:
    dc.reverse(reverse).load(0, 2, 1, True, True)
    assert dc.state == "CLOSED"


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
    dc.calibrated(at=0)
    m = dc.mark()
    dc.steps(2, +1, 300)
    assert dc.state == "CLOSED"
    dc.wait(300).steps(1, +1)
    assert dc.states(m) == ["OPENING"]
    assert not dc.manually_operated  # no opener's report tells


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
    m = dc.mark()
    # Long enough for the first step's stopped watchdog to fire
    dc.steps(1, +1).wait(12000)
    assert len(dc.logs("Encoder stopped", m)) == 1, dc.trace(m)
    assert dc.state == "CLOSED"
    # Moving away from the end keeps it
    assert dc.calibration[:2] == (0, 100)
    assert dc.log_texts("boundary", m) == []


@pytest.mark.parametrize("case", END_STEPS)
def test_step_back_to_an_end_after_a_calibrated_boot_stays_there(
    dc: Door, case: EndStep
) -> None:
    """After a calibrated boot no step gap is known, so a lone step's stopped watchdog waits 10 s.
    A door settling back to the end inside that wait has not moved."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(6000).steps(1, -case.away).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == case.end


@pytest.mark.parametrize("case", END_STEPS)
def test_bouncing_at_an_end_after_a_calibrated_boot_stays_there(
    dc: Door, case: EndStep
) -> None:
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    for _ in range(2):
        dc.steps(1, case.away).wait(6000).steps(1, -case.away).wait(6000)
    dc.wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == case.end


@pytest.mark.parametrize("case", END_STEPS)
def test_step_back_to_an_end_after_a_move_stays_there(dc: Door, case: EndStep) -> None:
    """Once a move set the step gap, the lone step's watchdog fires before the step back."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(100, -case.away).wait(12000)
    assert dc.state == case.end, dc.trace()
    m = dc.mark()
    dc.steps(1, case.away).wait(6000).steps(1, -case.away).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == case.end


@pytest.mark.parametrize("case", END_STEPS)
def test_wall_button_move_from_an_end_after_a_calibrated_boot_reports_it(
    dc: Door, case: EndStep
) -> None:
    """A real move from the end is still shown once it lasts 500 ms, and its end at the other."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.soft_stop_steps(100, case.away).wait(12000)
    assert dc.states(m) == [case.leaving, case.other], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_wall_button_reversal_from_an_end_after_a_calibrated_boot_reports_it(
    dc: Door, case: EndStep
) -> None:
    """A move from the end that turns back on the way is shown both ways, back to the end."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(20, case.away, 150).wait(150).soft_stop_steps(20, -case.away).wait(12000)
    assert dc.states(m) == [case.leaving, case.returning, case.end], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_wall_button_reversal_near_an_end_is_shown(dc: Door, case: EndStep) -> None:
    """A move shown leaving the end that turns back within a step of it is shown returning: the
    two-step wait is only for motion from rest."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(4, case.away, 200)
    assert dc.states(m) == [case.leaving], dc.trace(m)
    dc.wait(200).steps(3, -case.away, 200)
    assert dc.states(m) == [case.leaving, case.returning], dc.trace(m)
    dc.wait(200).steps(1, -case.away).wait(12000)
    assert dc.states(m) == [case.leaving, case.returning, case.end], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_right_after_a_step_back_at_the_start_of_a_move_is_not_sent(
    dc: Door, case: EndStep
) -> None:
    """Two steps away and one back, 300 ms apart, then a Stop: the latest step went back, so the
    door may be at rest, and a press would start a single-button opener. A Stop waits for the next
    step the same way."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(300).steps(1, case.away).wait(300).steps(1, -case.away)
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_after_a_step_off_an_end_and_two_back_is_not_sent(
    dc: Door, case: EndStep
) -> None:
    """One step off the end and two back toward it, 150 ms apart, then a Stop: the latest steps
    went against the move's first, so the door may be at rest, and a press would start it."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    for direction in (case.away, -case.away, -case.away):
        dc.steps(1, direction).wait(150)
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("first", [+1, -1], ids=["up-then-down", "down-then-up"])
@pytest.mark.parametrize("reverse", [False, True], ids=["normal", "reversed"])
def test_stop_after_a_confirmed_reversal_mid_travel_goes_out(
    dc: Door, reverse: bool, first: int
) -> None:
    """From STOPPED mid travel, three steps one way and three back, 100 ms apart: a reversal the
    encoder confirmed, the door moving, not yet shown so. A Stop goes out, though the count is
    back where the door sat."""
    dc.reverse(reverse)
    dc.calibrated(at=50)
    m = dc.mark()
    dc.steps(3, first, 100).wait(100).steps(3, -first, 100)
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_after_a_step_back_and_a_pause_is_not_sent(
    dc: Door, case: EndStep
) -> None:
    """Two steps away and one back, 150 ms apart, then nothing for 1.5 s: the door is at rest a
    step off the end, and a Stop sends nothing."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(2, case.away, 150).wait(150).steps(1, -case.away).wait(1500)
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


def _full_return(d: Door, case: EndStep) -> None:
    """Two steps away and two back, 150 ms apart: the door is back where it sat."""
    d.reverse(case.reverse)
    d.calibrated(at=case.at)
    for direction in (case.away, case.away, -case.away, -case.away):
        d.steps(1, direction).wait(150)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_after_a_full_return_to_an_end_is_not_sent(
    dc: Door, case: EndStep
) -> None:
    """Back where the door sat, at rest: a Stop sends nothing, as a press would start it."""
    _full_return(dc, case)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_move_after_a_full_return_to_an_end_goes_out_at_once(
    dc: Door, case: EndStep
) -> None:
    """A Close (or Open) to the other end from where the door sat goes out as one press, with no
    Stop ahead of it (a Close goes out as a toggle without an obstruction sensor)."""
    _full_return(dc, case)
    m = dc.mark()
    {"CLOSED": dc.close, "OPEN": dc.open}[case.other]()
    dc.wait(3000)
    assert dc.actions(m) == [{"CLOSED": "TOGGLE", "OPEN": "OPEN"}[case.other]], (
        dc.trace(m)
    )


@pytest.mark.parametrize("case", END_STEPS)
def test_position_after_a_full_return_to_an_end_goes_out_at_once(
    dc: Door, case: EndStep
) -> None:
    """A move to the middle from where the door sat goes out as one press, with no Stop first."""
    _full_return(dc, case)
    dc.durations(10, 10)
    m = dc.mark()
    dc.position(0.5).wait(100)
    assert dc.actions(m) == [{"CLOSED": "CLOSE", "OPEN": "OPEN"}[case.other]], dc.trace(
        m
    )


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_after_a_settle_step_and_back_is_not_sent(dc: Door, case: EndStep) -> None:
    """A door settling a step at the end and back has not moved: a Stop sends nothing."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(300).steps(1, -case.away)
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_after_a_bounce_at_an_end_shown_reached_is_not_sent(
    dc: Door, case: EndStep
) -> None:
    """A full move that slows into the end, shown there, then a one-step bounce back and a Stop
    500 ms later: the door is at rest, and a press would start a single-button opener. (A Stop
    before the end is shown still goes out: #879.)"""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(100, -case.away).wait(6000)
    assert dc.state == case.end, dc.trace()
    m = dc.mark()
    dc.steps(1, case.away).wait(500).stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("pattern", [(1, 1, -1), (1, 1, 1, -1)], ids=["2-1", "3-1"])
@pytest.mark.parametrize("case", END_STEPS)
def test_jittering_wall_button_move_from_an_end_reports_it(
    dc: Door, case: EndStep, pattern: tuple[int, ...]
) -> None:
    """A move whose encoder jitters one step back every few steps still travels: it is shown
    within about 500 ms, and a Stop then goes out and stops it."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    start = dc.now
    for _ in range(8):
        for step in pattern:
            dc.steps(1, step * case.away).wait(150)
    states = dc.since(m, "state")
    assert [e.text for e in states[:1]] == [case.leaving], dc.trace(m)
    assert states[0].t - start <= 1000, dc.trace(m)
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    dc.steps(2, case.away, 150).wait(12000)
    assert dc.state == "STOPPED", dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_two_lone_steps_from_an_end_show_motion_at_the_second(
    dc: Door, case: EndStep
) -> None:
    """Two steps the same way, 6 s apart, are two steps from where the door sat: that is motion,
    shown at the second step, and the door then stops off the end."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(6000)
    assert dc.states(m) == [], dc.trace(m)
    dc.steps(1, case.away)
    assert dc.states(m) == [case.leaving], dc.trace(m)
    dc.wait(12000)
    assert dc.states(m) == [case.leaving, "STOPPED"], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_soft_start_from_an_end_is_shown_at_its_third_step(
    dc: Door, case: EndStep
) -> None:
    """A door that starts slowly, 300 and 400 ms between its first steps, is shown at its third
    step: 700 ms in and two steps from where it sat."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(300).steps(1, case.away).wait(400)
    assert dc.states(m) == [], dc.trace(m)
    dc.steps(1, case.away)
    assert dc.states(m) == [case.leaving], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_move_after_a_step_back_to_an_end_times_from_its_own_start(
    dc: Door, case: EndStep
) -> None:
    """The step back to where the door sat ends the motion wait, so a real move 3 s later waits
    its own 500 ms: shown at its fifth 150 ms step, not its second."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.steps(1, case.away).wait(6000).steps(1, -case.away).wait(3000)
    dc.steps(4, case.away, 150)
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(150).steps(1, case.away)
    assert dc.states(m) == [case.leaving], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_commanded_move_from_an_end_after_a_calibrated_boot_reports_it(
    dc: Door, case: EndStep
) -> None:
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    dc.toggle().soft_stop_steps(100, case.away).wait(12000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.states(m) == [case.leaving, case.other], dc.trace(m)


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


def test_calibration_reset_at_rest_keeps_the_state(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.reset_calibration().wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "CLOSED"
    assert dc.calibration == (0, 0, 0, False, False)


class CountingDown(NamedTuple):
    """A move whose steps count down, from the end it leaves to the one it reaches."""

    reverse: bool
    moving: str
    end: str


COUNTING_DOWN = [
    pytest.param(CountingDown(False, "CLOSING", "CLOSED"), id="closing"),
    pytest.param(CountingDown(True, "OPENING", "OPEN"), id="reversed_opening"),
]


@pytest.mark.parametrize("move", COUNTING_DOWN)
def test_calibration_reset_just_after_landing_learns_that_end(
    dc: Door, move: CountingDown
) -> None:
    """The door has landed, and its stopped watchdog has yet to say so."""
    dc.reverse(move.reverse)
    dc.calibrated(at=100)
    m = dc.mark()
    dc.soft_stop_steps(100, -1).wait(1000).reset_calibration().wait(12000)
    assert dc.states(m) == [move.moving, move.end], dc.trace(m)
    assert dc.calibration == (0, 0, 0, True, False)


def test_calibration_reset_then_settling_back_a_step_learns_the_end(dc: Door) -> None:
    """The step back after the reset is the landed door settling, not a move of its own."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.soft_stop_steps(100, -1).wait(500).reset_calibration()
    dc.wait(500).steps(1, +1).wait(12000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)
    assert dc.calibration == (1, 0, 1, True, False)


@pytest.mark.parametrize("move", COUNTING_DOWN)
def test_calibration_reset_mid_move_with_no_more_steps(
    dc: Door, move: CountingDown
) -> None:
    """Stopped by itself there, as in any calibration: the end it was moving towards, learned
    again when a later move goes further, and never the one it came from."""
    dc.reverse(move.reverse)
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(4, -1, 300).reset_calibration().wait(12000)
    assert dc.states(m) == [move.moving, move.end], dc.trace(m)
    assert dc.calibration == (0, 0, 0, True, False)
    dc.soft_stop_steps(96, -1).wait(12000)
    assert dc.state == move.end
    assert dc.calibration == (-96, 0, -96, True, False)


@pytest.mark.parametrize("before", range(len(SOFT_STOP_GAPS)))
def test_calibration_reset_during_the_soft_stop_learns_the_end(
    dc: Door, before: int
) -> None:
    """Reset halfway through each gap of the slowdown: the move is one move to its last step."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(94, -1, 150)
    for gap in SOFT_STOP_GAPS[:before]:
        dc.wait(gap).steps(1, -1)
    half = SOFT_STOP_GAPS[before] // 2
    dc.wait(half).reset_calibration().wait(half).steps(1, -1)
    for gap in SOFT_STOP_GAPS[before + 1 :]:
        dc.wait(gap).steps(1, -1)
    dc.wait(12000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)
    assert len(dc.logs("Encoder stopped", m)) == 1, dc.trace(m)
    assert dc.calibration[2:] == (before - len(SOFT_STOP_GAPS), True, False)


def test_calibration_reset_after_a_stop_runs_what_waits(dc: Door) -> None:
    """An Open waits for the closing door to stop: it goes out, and no end is learned there."""
    dc.calibrated(at=100)
    dc.steps(10, -1, 300).stop().wait(100).open()
    m = dc.mark()
    dc.reset_calibration().wait(12000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.states(m)[:1] == ["STOPPED"], dc.trace(m)
    assert dc.calibration == (0, 0, 0, False, False)


def test_calibration_reset_after_a_stop_learns_no_end(dc: Door) -> None:
    """The door coasts on after a Stop from ratgdo and a calibration reset: no end is learned."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(30, -1, 150).stop().wait(100).reset_calibration()
    dc.wait(200).steps(2, -1, 300).wait(12000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "STOPPED"], dc.trace(m)
    assert dc.calibration == (0, 0, -2, False, False)


def test_calibration_reset_after_a_stop_with_no_coast_learns_no_end(dc: Door) -> None:
    """The same with no step after the reset: the door stopped mid-travel, not at an end."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(30, -1, 150).stop().wait(100).reset_calibration().wait(12000)
    assert dc.states(m) == ["CLOSING", "STOPPED"], dc.trace(m)
    assert dc.calibration == (0, 0, 0, False, False)


class Wobble(NamedTuple):
    """A door at rest at an end of 0 to 100 that settles a step off it."""

    at: int
    step: int
    reverse: bool
    end: str


WOBBLES = [
    pytest.param(Wobble(100, -1, False, "OPEN"), id="open"),
    pytest.param(Wobble(0, +1, False, "CLOSED"), id="closed"),
    pytest.param(Wobble(0, +1, True, "OPEN"), id="reversed_open"),
    pytest.param(Wobble(100, -1, True, "CLOSED"), id="reversed_closed"),
]


@pytest.mark.parametrize("wobble", WOBBLES)
@pytest.mark.parametrize("wait", [500, 1500])
def test_calibration_reset_after_a_wobble_at_rest_learns_no_end(
    dc: Door, wobble: Wobble, wait: int
) -> None:
    """The step off the end is not a move towards the other one: the door stays as shown."""
    dc.reverse(wobble.reverse)
    dc.calibrated(at=wobble.at)
    m = dc.mark()
    dc.steps(1, wobble.step).wait(wait).reset_calibration().wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == wobble.end
    assert dc.calibration == (0, 0, 0, False, False)


def test_close_after_a_wobble_and_a_calibration_reset(dc: Door) -> None:
    dc.calibrated(at=100).steps(1, -1).wait(500).reset_calibration().wait(12000)
    m = dc.mark()
    dc.close()
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def test_calibration_reset_between_the_steps_of_a_wobble(dc: Door) -> None:
    """Off the end and back again after the reset, slower than REPORT_WAIT_MS: no motion shown."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(1, -1).wait(400).reset_calibration().wait(400).steps(1, +1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "OPEN"


@pytest.mark.parametrize("move", COUNTING_DOWN)
@pytest.mark.parametrize("before", [1, 2, 3])
def test_calibration_reset_before_a_new_move_is_shown(
    dc: Door, move: CountingDown, before: int
) -> None:
    """The door has started, and still reads at rest: the rest of the move, its slowdown included,
    ends and is learned as one move, and so is the way back."""
    dc.reverse(move.reverse)
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(before, -1, 150).wait(50).reset_calibration()
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(100).soft_stop_steps(100 - before, -1).wait(12000)
    assert dc.states(m) == [move.moving, move.end], dc.trace(m)
    assert len(dc.logs("Encoder stopped", m)) == 1, dc.trace(m)
    assert dc.calibration == (before - 100, 0, before - 100, True, False)
    dc.soft_stop_steps(100, +1).wait(12000)
    assert dc.calibration == (before - 100, before, before, True, True)


def test_calibration_reset_after_a_wobble_leaves_nothing_for_the_next_move(
    dc: Door,
) -> None:
    """A Stop in the first steps of a move marks it stopped by ratgdo; the next move is not."""
    dc.calibrated(at=100).steps(2, -1, 150).stop().reset_calibration().wait(12000)
    assert dc.state == "OPEN"
    m = dc.mark()
    dc.soft_stop_steps(98, -1).wait(12000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)
    assert dc.calibration == (-98, 0, -98, True, False)


def test_calibration_reset_runs_what_waits_for_the_door_to_settle(dc: Door) -> None:
    """A Close waits behind a Stop in a move's first steps, and only the stopped watchdog ends that
    wait: it still does after the reset."""
    dc.calibrated(at=100).steps(2, -1, 150).stop().close()
    m = dc.mark()
    dc.reset_calibration().wait(12000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def _security_plus_reset_after_landing(door: Door) -> None:
    door.calibrated(at=100).received("CLOSING")
    m = door.mark()
    door.soft_stop_steps(100, -1).wait(500).reset_calibration()
    door.received("CLOSED").wait(12000)
    assert door.states(m) == ["CLOSED"], door.trace(m)
    assert door.calibration == (0, 0, 0, True, False)


def test_calibration_reset_after_landing_security_plus_2(sp2_enc: Door) -> None:
    _security_plus_reset_after_landing(sp2_enc)


def test_calibration_reset_after_landing_security_plus_1(sp1_enc: Door) -> None:
    _security_plus_reset_after_landing(sp1_enc)


def _security_plus_reset_after_closed_is_reported(door: Door) -> None:
    """CLOSED came while the last steps settled: the reset is at rest, so the end is learned by the
    next full moves."""
    door.calibrated(at=100).received("CLOSING")
    m = door.mark()
    door.soft_stop_steps(99, -1).received("CLOSED").wait(300).steps(1, -1)
    door.wait(500).reset_calibration().wait(12000)
    assert door.states(m) == ["CLOSED"], door.trace(m)
    assert door.calibration == (0, 0, 0, False, False)
    door.received("OPENING").soft_stop_steps(100, +1).received("OPEN").wait(12000)
    assert door.calibration == (0, 100, 100, False, True)
    door.received("CLOSING").soft_stop_steps(100, -1).received("CLOSED").wait(12000)
    assert door.calibration == (0, 100, 0, True, True)
    assert door.state == "CLOSED"


def test_calibration_reset_after_closed_is_reported_security_plus_2(
    sp2_enc: Door,
) -> None:
    _security_plus_reset_after_closed_is_reported(sp2_enc)


def test_calibration_reset_after_closed_is_reported_security_plus_1(
    sp1_enc: Door,
) -> None:
    _security_plus_reset_after_closed_is_reported(sp1_enc)


def test_slow_opener_is_one_move(dc: Door) -> None:
    """A slow jackshaft opener steps every 2.5 s; the door is moving the whole time."""
    dc.calibrated(at=0)
    m = dc.mark()
    dc.open().steps(7, +1, 2500)
    assert not dc.logs("Encoder stopped", m), dc.trace(m)
    assert dc.state == "OPENING"
    dc.wait(10000)
    assert dc.state == "STOPPED"


def test_recalibration_reports_the_closed_end(dc: Door) -> None:
    dc.calibrated(at=100)
    dc.reset_calibration()
    m = dc.mark()
    dc.steps(8, -1, 300).wait(3000)
    assert dc.logs("initial lower(min) boundary", m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_short_move_to_the_closed_end_reports_closed(dc: Door) -> None:
    dc.calibrated(at=8, closed=0, opened=8)
    dc.received("OPEN")  # the state boot or a missed report left behind
    m = dc.mark()
    dc.steps(8, -1, 20).wait(3000)
    assert dc.state == "CLOSED", dc.trace(m)


def test_toggle_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 300).toggle().steps(2, +1, 300).wait(3000)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED"


def test_stop_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(6, +1, 300).stop().wait(3000)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED"


def test_learned_duration_is_the_travel_time(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(100, +1, 100).wait(3000)
    # The door moves from the first step (1000) to the last (10900). Main only reports OPENING at
    # 1600, after half a second of motion, so a fix may time from either point.
    assert 9.3 <= round(dc.duration(), 1) <= 9.9


def test_stop_between_steps_during_calibration_learns_no_end(dc: Door) -> None:
    """The Stop comes after the last step, as it usually does: the door halts on it."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(6, +1, 300).wait(200).stop().wait(3000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_toggle_between_steps_during_calibration_learns_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 300).wait(200).toggle().wait(3000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@known_bug("the Open only stops the door")
def test_open_while_calibrating_a_close_is_a_commanded_stop(dc: Door) -> None:
    """Any pulse to a moving door can stop it: where it then stops is not learned as an end, and the
    Open goes out again."""
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(3, -1, 300).open().wait(100).steps(1, -1).wait(12000)
    assert dc.actions(m) == ["OPEN", "OPEN"], dc.trace(m)
    assert dc.calibration == (0, 0, -4, False, False), dc.trace(m)


def test_calibration_move_reports_motion(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(8, -1, 300).wait(3000)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)


def test_first_step_after_boot_waits_the_longest_watchdog(dc: Door) -> None:
    """No step gap is known yet, so a slow door is not cut off before its second step."""
    dc.calibrated(at=50)
    dc.steps(1, +1).wait(9999)
    assert dc.timer_pending("encoder_stopped"), dc.trace()
    dc.wait(1)
    assert not dc.timer_pending("encoder_stopped"), dc.trace()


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


def test_soft_stop_slowing_near_the_end_is_one_move(dc: Door) -> None:
    """Openers slow down near the limit to close quietly: the growing step gaps stay one move."""
    dc.calibrated(at=66)
    m = dc.mark()
    dc.close().steps(60, -1, 150)
    for gap in SOFT_STOP_GAPS:
        dc.wait(gap - 1).steps(1, -1)
    dc.wait(6000)
    assert len(dc.logs("Encoder stopped", m)) == 1, dc.trace(m)
    assert dc.calibration[0] == 0, dc.trace(m)
    assert dc.states(m) == ["CLOSING", "CLOSED"], dc.trace(m)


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


def test_toggle_between_slow_steps_during_calibration_learns_no_end(dc: Door) -> None:
    """A slow opener is still moving 2.2 s after its last step: a Toggle then is a commanded stop."""
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.steps(6, +1, 2500).wait(2200).toggle().wait(12000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.calibration[4] is False, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_fast_move_after_a_slow_one_stops_two_seconds_after_its_last_step(
    dc: Door,
) -> None:
    dc.calibrated(at=0)
    dc.open().steps(5, +1, 2500).wait(6000)
    dc.steps(6, -1, 300)
    last = dc.now
    dc.wait(6000)
    assert dc.since(kind="state")[-1].t == last + 2000, dc.trace()


def test_a_turn_is_not_a_gap(dc: Door) -> None:
    """A wobble at a limit does not stretch the watchdog of the next move."""
    dc.calibrated(at=0)
    dc.open().steps(100, +1, 30).wait(3000)
    m = dc.mark()
    dc.steps(1, -1).wait(4000).steps(1, +1).wait(2000)
    assert dc.state == "OPEN"
    assert dc.logs("Encoder stopped", m)


def test_stop_while_calibrating_keeps_the_count_across_a_reboot(dc: Door) -> None:
    """A Stop mid-travel while only the closed end is known saves where the door stopped, so after a
    reboot the open end it then reaches is learned at its real count.
    """
    dc.load(0, 0, 0, True, False)  # closed end learned at 0, open end not yet
    m = dc.mark()
    dc.open().steps(6, +1, 300).stop().wait(5000)
    saved = [
        0,
        0,
        0,
        1,
        0,
    ]  # what the reboot restores: the last save, or the boot calibration
    for e in dc.since(m, "save"):
        saved = [int(f.split("=")[1]) for f in e.text.split()]
    assert saved[2] == 6, dc.trace(m)
    dc.load(saved[0], saved[1], saved[2], bool(saved[3]), bool(saved[4]))
    m = dc.mark()
    dc.open().steps(94, +1, 300).wait(
        12000
    )  # on to the open end, 100 counts from closed
    assert dc.calibration[1] == 100, dc.trace(m)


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
    """The door never moves after Open: no step, so it is still closed when its time is over."""
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    dc.open().wait(20000)
    assert dc.state == "CLOSED", dc.trace(m)
    assert dc.states(m) == [], dc.trace(m)
    assert not dc.since(m, "query_status"), dc.trace(m)  # nothing would answer


def test_unanswered_close_is_not_assumed_closed(dc: Door) -> None:
    dc.obstruction_sensor().calibrated(at=100).durations(10, 10)
    m = dc.mark()
    dc.close().wait(20000)
    assert dc.state == "OPEN", dc.trace(m)
    assert dc.states(m) == [], dc.trace(m)
    assert not dc.since(m, "query_status"), dc.trace(m)


def test_stop_called_off_before_it_went_out_learns_the_end(dc: Door) -> None:
    """Open, then Stop and Open inside the Open's press: the second Open calls the waiting Stop
    off, so no Stop reaches the opener. The door slows into the open end within the coast a Stop
    would have had, and that end is learned.
    """
    dc.load(0, 0, 0, True, False)
    m = dc.mark()
    dc.open().steps(3, +1, 150)
    dc.wait(50).stop().wait(50).open()
    # The soft-stop slowdown into the open end
    for gap in (150, 300, 500, 800):
        dc.wait(gap).steps(1, +1)
    dc.wait(3000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.calibration == (0, 7, 7, True, True), dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_open_called_off_before_it_went_out_is_not_corrected(dc: Door) -> None:
    """Discrete outputs: the door starts closing just before a Close, and once it reads CLOSING
    an Open and a Close come inside the Close's press. The second Close calls the waiting Open
    off, so no Open reaches the opener and the door closing on is the right way: no corrective
    Stop and no retried Open.
    """
    dc.calibrated(at=20).discrete_pins()
    m = dc.mark()
    dc.steps(1, -1).wait(100).close().steps(6, -1, 100)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.wait(10).open().wait(20).close()
    dc.wait(70).steps(8, -1, 150)
    # The soft-stop slowdown into the closed end
    for gap in SOFT_STOP_GAPS[:4]:
        dc.wait(gap).steps(1, -1)
    dc.wait(3000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_open_calling_off_a_corrective_stop_keeps_opening(dc: Door) -> None:
    """Close at a door stopped mid-travel starts it opening, so a corrective Stop waits behind the
    Close's press. An Open in the release gap calls the Stop off: the door opening on is what the
    last press asked for, so no second correction stops it, and it runs to the open end.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(7, +1, 85)
    assert dc.state == "OPENING", dc.trace(m)
    dc.wait(30).open()
    dc.wait(60).soft_stop_steps(43, +1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert len(dc.logs("Wrong direction detected", m)) == 1, dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_close_calling_off_a_corrective_stop_keeps_closing(dc: Door) -> None:
    """Open at a door stopped mid-travel starts it closing, so a corrective Stop waits behind the
    Open's press. A Close in the release gap calls the Stop off: the door closing on is what the
    last press asked for, so no second correction stops it, and it runs to the closed end.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(7, -1, 85)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.wait(30).close()
    dc.wait(60).soft_stop_steps(43, -1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert len(dc.logs("Wrong direction detected", m)) == 1, dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_toggle_calling_off_a_waiting_toggle_keeps_the_close_direction(
    dc: Door,
) -> None:
    """A Close starts the door closing, and two Toggles come in the release gap: the second calls
    the waiting first off, so only the Close reached the opener. When the door then turns and
    opens, it is corrected as after the Close alone: a Stop goes out.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(7, -1, 85)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.wait(10).toggle().wait(20).toggle()
    dc.wait(60).steps(5, -1, 150)
    dc.wait(150).steps(6, +1, 150).wait(600)
    assert dc.logs("Wrong direction detected (wanted close, got opening)", m), dc.trace(
        m
    )
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


class EndStop(NamedTuple):
    """A move by hand from `at` that stops by itself at `last`, the calibrated range it leaves and
    whether it logs the boundary snapped or extended."""

    reverse: bool
    at: int
    last: int
    state: str
    ends: tuple[int, int]
    verb: str


@pytest.mark.parametrize(
    "case",
    [
        pytest.param(
            EndStop(False, 40, 1, "CLOSED", (1, 100), "snapped"),
            id="closed-snapped-decreasing",
        ),
        pytest.param(
            EndStop(False, 40, -3, "CLOSED", (-3, 100), "extended"),
            id="closed-extended-decreasing",
        ),
        pytest.param(
            EndStop(False, 60, 99, "OPEN", (0, 99), "snapped"),
            id="open-snapped-increasing",
        ),
        pytest.param(
            EndStop(False, 60, 103, "OPEN", (0, 103), "extended"),
            id="open-extended-increasing",
        ),
        pytest.param(
            EndStop(True, 60, 99, "CLOSED", (0, 99), "snapped"),
            id="closed-snapped-increasing-reversed",
        ),
        pytest.param(
            EndStop(True, 60, 103, "CLOSED", (0, 103), "extended"),
            id="closed-extended-increasing-reversed",
        ),
        pytest.param(
            EndStop(True, 40, 1, "OPEN", (1, 100), "snapped"),
            id="open-snapped-decreasing-reversed",
        ),
        pytest.param(
            EndStop(True, 40, -3, "OPEN", (-3, 100), "extended"),
            id="open-extended-decreasing-reversed",
        ),
    ],
)
def test_stop_at_an_end_moves_its_boundary(dc: Door, case: EndStop) -> None:
    """A door that stops by itself within a step of an end, or past it, moves that end to where
    it stopped, reports the end and saves the new range."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    m = dc.mark()
    move = case.last - case.at
    dc.soft_stop_steps(abs(move), 1 if move > 0 else -1).wait(6000)
    lo, hi = case.ends
    assert dc.state == case.state, dc.trace(m)
    assert dc.calibration == (lo, hi, case.last, True, True), dc.trace(m)
    assert dc.log_texts("boundary", m) == [
        f"I Encoder: {case.state} boundary {case.verb} to {case.last} (min={lo} max={hi})"
    ]
    assert saved_calibration(dc.since(m, "save")[-1]) == (lo, hi, case.last, 1, 1)


@pytest.mark.parametrize(
    ("direction", "min_cal", "calibration", "log"),
    [
        (
            -1,
            True,
            (-11, 0, -11, True, False),
            "D Encoder: re-set lower(min) boundary to -11",
        ),
        (
            +1,
            False,
            (0, 11, 11, False, True),
            "D Encoder: re-set upper(max) boundary to 11",
        ),
    ],
    ids=["lower", "upper"],
)
def test_calibration_stop_at_the_learned_end_again_resets_it(
    dc: Door,
    direction: int,
    min_cal: bool,
    calibration: tuple[int, int, int, bool, bool],
    log: str,
) -> None:
    """Before the other end is seen, a stop at the end already learned learns it again."""
    dc.load(0, 0, 0, min_cal, not min_cal)
    m = dc.mark()
    dc.soft_stop_steps(11, direction).wait(6000)
    assert dc.calibration == calibration, dc.trace(m)
    assert dc.log_texts("boundary", m) == [log]


def test_open_after_a_close_starts_the_door_opening_keeps_it_opening(dc: Door) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction for the wrong way
    waits to stop it. An Open 126 ms after the Close is the last press and asks for the way the
    door already goes: the correction is dropped, no Stop goes out, and the door runs to the open
    end on the one Close press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(3, +1, 60).wait(6).open()
    dc.wait(54).soft_stop_steps(47, +1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_close_after_an_open_starts_the_door_closing_keeps_it_closing(dc: Door) -> None:
    """Open at a door stopped mid-travel starts it closing, and the correction for the wrong way
    waits to stop it. A Close 126 ms after the Open is the last press and asks for the way the
    door already goes: the correction is dropped, no Stop goes out, and the door runs to the
    closed end on the one Open press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(3, -1, 60).wait(6).close()
    dc.wait(54).soft_stop_steps(47, -1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_open_after_the_correction_stop_went_out_opens_once_at_rest(dc: Door) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction's Stop goes out
    after the Close's press. An Open after that comes too late to keep the door going: it
    replaces the retried Close and goes out once the door has stopped.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(11, +1, 60).wait(200).open().wait(4000)
    acts = dc.since(m, "action")
    assert [e.text for e in acts] == ["TOGGLE", "STOP", "OPEN"], dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[2].t >= stopped[0].t, dc.trace(m)


def test_toggles_cancelling_after_an_open_kept_the_door_opening_keep_it_opening(
    dc: Door,
) -> None:
    """Close at a door stopped mid-travel starts it opening, and an Open in the release gap calls
    the corrective Stop off. Two Toggles then cancel each other before the gap ends: the Open is
    still the last press that counts, so the door keeps opening with no further correction.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(7, +1, 85)
    assert dc.state == "OPENING", dc.trace(m)
    dc.wait(30).open().wait(20).toggle().wait(20).toggle()
    dc.wait(20).soft_stop_steps(43, +1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_toggles_cancelling_after_a_close_kept_the_door_closing_keep_it_closing(
    dc: Door,
) -> None:
    """Open at a door stopped mid-travel starts it closing, and a Close in the release gap calls
    the corrective Stop off. Two Toggles then cancel each other before the gap ends: the Close is
    still the last press that counts, so the door keeps closing with no further correction.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(7, -1, 85)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.wait(30).close().wait(20).toggle().wait(20).toggle()
    dc.wait(20).soft_stop_steps(43, -1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_stop_then_open_after_a_close_starts_the_door_opening_keeps_it_opening(
    dc: Door,
) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction for the wrong way
    waits to stop it. A Stop at 150 ms is the user's own press and calls the correction off; an
    Open at 300 ms then replaces the waiting Stop and asks for the way the door already goes. Only
    the Close press goes out, and the door runs to the open end.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 60).wait(90).stop()
    dc.steps(2, +1, 60).wait(90).open()
    dc.steps(40, +1, 150)
    # The soft-stop slowdown into the open end
    dc.soft_stop(+1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_stop_after_a_close_starts_the_door_opening_stops_it_once(dc: Door) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction for the wrong way
    waits to stop it. A Stop at 150 ms is the user's own press and calls the correction off: the
    Stop goes out once the Close's press ends, the door stays stopped, and nothing retries the
    Close.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 60).wait(90).stop()
    # The door runs on until the Stop's press goes out after the Close's, then stops
    dc.steps(8, +1, 60).wait(6000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_stop_then_close_after_a_close_starts_the_door_opening_closes_it(
    dc: Door,
) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction for the wrong way
    waits to stop it. A Stop and then a Close again do not ask for the way the door goes: the
    correction stays, its Stop goes out after the Close's press, and the Close goes out once the
    door has stopped.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 60).wait(90).stop()
    dc.steps(2, +1, 60).wait(90).close()
    # The door runs on until the Stop's press goes out after the Close's, then stops
    dc.steps(6, +1, 60).wait(4000)
    acts = dc.since(m, "action")
    assert [e.text for e in acts[:2]] == ["TOGGLE", "STOP"], dc.trace(m)
    assert len(acts) == 3, dc.trace(m)
    # The correction's own Stop, out as soon as the Close's press releases
    assert acts[1].t - acts[0].t == PRESS_MS + PRESS_RELEASE_MS, dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[2].t >= stopped[0].t, dc.trace(m)


def test_open_after_the_correction_stop_was_queued_keeps_the_door_opening(
    dc: Door,
) -> None:
    """Close at a door stopped mid-travel starts it opening, and the correction's Stop is queued
    behind the Close's press at 500 ms. An Open at 550 ms, before that Stop goes out, asks for the
    way the door already goes: it calls the Stop off and sends nothing, so the door runs to the
    open end on the one Close press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(3, +1, 200).wait(150).open()
    dc.wait(50).steps(41, +1, 200)
    # The soft-stop slowdown into the open end
    dc.soft_stop(+1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_close_after_the_correction_stop_was_queued_keeps_the_door_closing(
    dc: Door,
) -> None:
    """Open at a door stopped mid-travel starts it closing, and the correction's Stop is queued
    behind the Open's press at 500 ms. A Close at 550 ms, before that Stop goes out, asks for the
    way the door already goes: it calls the Stop off and sends nothing, so the door runs to the
    closed end on the one Open press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(3, -1, 200).wait(150).close()
    dc.wait(50).steps(41, -1, 200)
    # The soft-stop slowdown into the closed end
    dc.soft_stop(-1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def _calibrate_this_boot(d: Door, first: int, reverse: bool, end: str) -> None:
    """Boot uncalibrated and learn both ends with two full moves, `first` the first move's step,
    to rest at `end`. A setup that goes wrong raises RuntimeError, not AssertionError, so a strict
    known_bug cannot pass it off as the bug."""
    d.reverse(reverse)
    d.load(0, 0, 0, False, False)
    d.soft_stop_steps(120, first).wait(6000)
    d.soft_stop_steps(120, -first).wait(6000)
    if d.calibration[3:] != (True, True) or d.state != end:
        raise RuntimeError(
            f"calibration did not end at {end}: {d.calibration}\n{d.trace()}"
        )
    d.events.clear()


def test_one_step_from_open_after_calibrating_stays_open(dc: Door) -> None:
    _calibrate_this_boot(dc, -1, reverse=False, end="OPEN")
    m = dc.mark()
    dc.steps(1, -1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "OPEN"


def test_one_step_from_closed_after_calibrating_stays_closed(dc: Door) -> None:
    _calibrate_this_boot(dc, +1, reverse=False, end="CLOSED")
    m = dc.mark()
    dc.steps(1, +1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "CLOSED"


def test_reverse_encoder_one_step_from_open_after_calibrating_stays_open(
    dc: Door,
) -> None:
    _calibrate_this_boot(dc, +1, reverse=True, end="OPEN")
    m = dc.mark()
    dc.steps(1, +1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "OPEN"


def test_reverse_encoder_one_step_from_closed_after_calibrating_stays_closed(
    dc: Door,
) -> None:
    _calibrate_this_boot(dc, -1, reverse=True, end="CLOSED")
    m = dc.mark()
    dc.steps(1, -1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "CLOSED"


@pytest.mark.parametrize(
    ("first", "end", "after"),
    [
        pytest.param(+1, "CLOSED", ("OPEN", 1.0), id="is_open"),
        pytest.param(-1, "OPEN", ("CLOSED", 0.0), id="is_closed"),
    ],
)
def test_encoder_reverse_turned_on_after_calibrating_turns_the_door_state(
    dc: Door, first: int, end: str, after: tuple[str, float]
) -> None:
    """The setup of the README for an encoder fitted the other way round."""
    _calibrate_this_boot(dc, first, reverse=False, end=end)
    m = dc.mark()
    dc.reverse().recalculate()
    assert (dc.state, dc.door_position) == after, dc.trace(m)


@pytest.mark.parametrize(
    ("first", "after"),
    [
        pytest.param(-1, ("OPEN", 1.0), id="is_open"),
        pytest.param(+1, ("CLOSED", 0.0), id="is_closed"),
    ],
)
def test_encoder_reverse_turned_on_after_the_first_move_turns_the_door_state(
    dc: Door, first: int, after: tuple[str, float]
) -> None:
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.soft_stop_steps(120, first).wait(6000)
    set_up(dc, sorted(dc.calibration[3:]) == [False, True])
    dc.reverse().recalculate()
    assert (dc.state, dc.door_position) == after, dc.trace(m)
    dc.recalculate()  # turned on once more
    assert (dc.state, dc.door_position) == after, dc.trace(m)


def test_encoder_reverse_turned_on_during_a_move_turns_the_direction(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.steps(20, +1)
    set_up(dc, dc.state == "OPENING")
    m = dc.mark()
    dc.reverse().recalculate()
    dc.steps(20, +1)
    assert dc.states(m) == ["STOPPED", "CLOSING"], dc.trace(m)


def test_encoder_reverse_leaves_a_door_moving_after_learning_one_end(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    dc.soft_stop_steps(120, +1).wait(6000)
    dc.steps(20, -1)
    set_up(
        dc,
        dc.state == "CLOSING" and sorted(dc.calibration[3:]) == [False, True],
    )
    m = dc.mark()
    dc.reverse().recalculate()
    assert dc.states(m) == [], dc.trace(m)


def test_encoder_reverse_leaves_a_door_at_an_end_with_no_end_learned(dc: Door) -> None:
    dc.load(0, 0, 0, False, False)
    dc.soft_stop_steps(120, +1).wait(6000)
    dc.reset_calibration()
    set_up(dc, dc.state == "OPEN" and dc.calibration[3:] == (False, False))
    m = dc.mark()
    dc.reverse().recalculate()
    assert dc.states(m) == [], dc.trace(m)


def test_one_step_from_open_after_a_calibrated_boot_stays_open(dc: Door) -> None:
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(1, -1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "OPEN"


def test_one_step_from_closed_after_a_calibrated_boot_stays_closed(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.steps(1, +1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "CLOSED"


def test_reverse_encoder_one_step_from_open_after_a_calibrated_boot_stays_open(
    dc: Door,
) -> None:
    dc.reverse()
    dc.calibrated(at=0)
    m = dc.mark()
    dc.steps(1, +1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "OPEN"


def test_reverse_encoder_one_step_from_closed_after_a_calibrated_boot_stays_closed(
    dc: Door,
) -> None:
    dc.reverse()
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(1, -1).wait(12000)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == "CLOSED"


@pytest.mark.parametrize("open_at", [450, 550, 590])
def test_stop_then_open_in_the_release_gap_keeps_the_door_opening(
    dc: Door, open_at: int
) -> None:
    """Close at a door stopped mid-travel starts it opening, and a Stop at 150 ms waits behind the
    Close's press. The correction's Stop is armed, then queued at 500 ms; an Open before it goes
    out at 600 ms asks for the way the door already goes: it calls the Stop off and sends nothing,
    so the door runs to the open end on the one Close press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(1, +1).wait(150).stop()
    dc.wait(50).steps(2, +1, 200)
    dc.wait(open_at - 400).open()
    dc.wait(600 - open_at).steps(41, +1, 200)
    dc.soft_stop(+1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


@pytest.mark.parametrize("close_at", [450, 550, 590])
def test_stop_then_close_in_the_release_gap_keeps_the_door_closing(
    dc: Door, close_at: int
) -> None:
    """Open at a door stopped mid-travel starts it closing, and a Stop at 150 ms waits behind the
    Open's press. The correction's Stop is armed, then queued at 500 ms; a Close before it goes
    out at 600 ms asks for the way the door already goes: it calls the Stop off and sends nothing,
    so the door runs to the closed end on the one Open press.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(1, -1).wait(150).stop()
    dc.wait(50).steps(2, -1, 200)
    dc.wait(close_at - 400).close()
    dc.wait(600 - close_at).steps(41, -1, 200)
    dc.soft_stop(-1)
    # Past the stopped watchdog, which waits longer after the slowdown's long gaps
    dc.wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_stop_then_open_after_the_correction_stop_went_out_opens_once_at_rest(
    dc: Door,
) -> None:
    """Close at a door stopped mid-travel starts it opening, a Stop at 150 ms waits behind the
    Close's press, and the correction's Stop goes out at 600 ms. An Open at 650 ms comes too late
    to keep the door going: the Stop that went out stays, and the Open goes out once the door has
    stopped.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(1, +1).wait(150).stop()
    dc.wait(50).steps(3, +1, 200).wait(50).open()
    # The door coasts to a stop after the Stop
    dc.wait(50).steps(1, +1).wait(4000)
    acts = dc.since(m, "action")
    assert [e.text for e in acts] == ["TOGGLE", "STOP", "OPEN"], dc.trace(m)
    assert acts[1].t - acts[0].t == PRESS_MS + PRESS_RELEASE_MS, dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[2].t >= stopped[0].t, dc.trace(m)


def test_open_after_a_toggle_waiting_behind_a_sent_stop_opens_once_at_rest(
    dc: Door,
) -> None:
    """The door opens, and a Stop goes out while it still reads OPENING. A Toggle at 300 ms waits
    behind the Stop's press, and an Open at 550 ms calls the Toggle off. The Stop already reached
    the opener, so the Open waits for the door to stop, then goes out.
    """
    dc.calibrated(at=20)
    dc.open().steps(20, +1, 150)
    assert dc.state == "OPENING", dc.trace()
    m = dc.mark()
    dc.stop().steps(3, +1, 150).toggle().wait(150).steps(1, +1).wait(100).open()
    # The door coasts to a stop after the Stop
    dc.wait(4000)
    acts = dc.since(m, "action")
    assert [e.text for e in acts] == ["STOP", "OPEN"], dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[1].t >= stopped[0].t, dc.trace(m)


def test_wall_button_move_after_calibrating_reports_closing(dc: Door) -> None:
    """Motion from an end is reported once it lasts 500 ms, as after a calibrated boot: by the
    fifth 150 ms step."""
    _calibrate_this_boot(dc, -1, reverse=False, end="OPEN")
    m = dc.mark()
    dc.steps(4, -1, 150)
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(150).steps(1, -1)
    assert dc.states(m) == ["CLOSING"], dc.trace(m)


def test_reverse_encoder_wall_button_move_after_calibrating_reports_opening(
    dc: Door,
) -> None:
    _calibrate_this_boot(dc, +1, reverse=True, end="OPEN")
    dc.close()
    dc.soft_stop_steps(120, +1).wait(6000)
    m = dc.mark()
    dc.steps(4, -1, 150)
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(150).steps(1, -1)
    assert dc.states(m) == ["OPENING"], dc.trace(m)


def test_close_after_calibrating_reports_closing(dc: Door) -> None:
    _calibrate_this_boot(dc, -1, reverse=False, end="OPEN")
    m = dc.mark()
    dc.close().steps(5, -1, 150)
    assert dc.states(m) == ["CLOSING"], dc.trace(m)


def test_reverse_encoder_open_after_calibrating_reports_opening(dc: Door) -> None:
    _calibrate_this_boot(dc, +1, reverse=True, end="OPEN")
    dc.close()
    dc.soft_stop_steps(120, +1).wait(6000)
    m = dc.mark()
    dc.open().steps(5, -1, 150)
    assert dc.states(m) == ["OPENING"], dc.trace(m)


def test_wall_button_move_from_mid_travel_after_calibrating_reports_opening(
    dc: Door,
) -> None:
    """Steps from a door stopped mid travel also wait 500 ms, as after a calibrated boot."""
    _calibrate_this_boot(dc, -1, reverse=False, end="OPEN")
    dc.close().steps(40, -1, 150).stop().wait(6000)
    assert dc.state == "STOPPED", dc.trace()
    m = dc.mark()
    dc.steps(4, +1, 150)
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(150).steps(1, +1)
    assert dc.states(m) == ["OPENING"], dc.trace(m)


def test_reverse_encoder_wall_button_move_from_mid_travel_after_calibrating_reports_opening(
    dc: Door,
) -> None:
    _calibrate_this_boot(dc, +1, reverse=True, end="OPEN")
    dc.close().steps(40, +1, 150).stop().wait(6000)
    assert dc.state == "STOPPED", dc.trace()
    m = dc.mark()
    dc.steps(4, -1, 150)
    assert dc.states(m) == [], dc.trace(m)
    dc.wait(150).steps(1, -1)
    assert dc.states(m) == ["OPENING"], dc.trace(m)


def test_an_open_called_off_before_the_first_step_corrects_no_move(dc: Door) -> None:
    """The Open waits for the Toggle's press to end; the Stop calls it off and stops the door the
    Toggle started."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.toggle().open().stop().steps(5, -1, 200)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_a_stop_is_sent_for_a_door_that_the_end_of_a_move_started(dc: Door) -> None:
    """Booted partway, and the opener ignored the Open: the pulse of the move's STOP started the door.
    A Stop after that is a new press."""
    dc.durations(18, 18).position(0.5).wait(27_100)
    assert dc.actions() == ["OPEN", "STOP"], dc.trace()
    dc.steps(90, 1, 150)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace()


def test_a_repeated_open_keeps_the_correction_of_a_door_that_goes_down(
    dc: Door,
) -> None:
    """The second Open sends nothing, and the door that goes down is stopped and sent up."""
    dc.calibrated(at=50).open().open().wait(200).steps(3, -1).wait(5000)
    assert dc.actions() == ["OPEN", "STOP", "OPEN"], dc.trace()


def test_a_reversal_keeps_the_position_the_encoder_measured(dc: Door) -> None:
    dc.calibrated().durations(10, 10)
    dc.steps(60, 1, 30).steps(3, -1, 30).wait(10_000)
    assert dc.state == "STOPPED", dc.trace()
    assert dc.door_position == pytest.approx(0.57), dc.trace()


def test_a_reported_reversal_keeps_the_position_the_encoder_measured(
    sp2_enc: Door,
) -> None:
    sp2_enc.calibrated().durations(10, 10).sp2_status("CLOSED").sp2_status("OPENING")
    sp2_enc.steps(60, 1, 30).sp2_status("CLOSING")
    assert sp2_enc.door_position == pytest.approx(0.6), sp2_enc.trace()
