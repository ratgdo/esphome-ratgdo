"""While the ends are being learned, a door at rest that shifts a step or two (wind, a push, the door
settling) has not moved to an end: it learns none and is shown as before (#923)."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

from .door import END_STEPS, Door, EndStep

# Longer than the stopped watchdog can wait
AT_REST_MS = 12000

CASES = pytest.mark.parametrize("case", END_STEPS)


@pytest.fixture(params=["secplus1_enc", "secplus2_enc"])
def secplus(
    request: pytest.FixtureRequest, door_lib: Callable[[str], ctypes.CDLL]
) -> Iterator[Door]:
    d = Door(door_lib(request.param))
    yield d
    d.close_handle()


def _reset_at_rest(d: Door, case: EndStep) -> int:
    """At rest at an end, then "Reset encoder calibration"."""
    d.reverse(case.reverse)
    d.calibrated(at=case.at, reverse=case.reverse)
    d.wait(1000).reset_calibration().wait(1000)
    return d.mark()


@CASES
@pytest.mark.parametrize("steps", [1, 2])
def test_steps_at_rest_after_a_reset_learn_no_end(
    dc: Door, case: EndStep, steps: int
) -> None:
    m = _reset_at_rest(dc, case)
    dc.steps(steps, case.away, 200).wait(AT_REST_MS)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.state == case.end
    assert dc.calibration[3:] == (False, False), dc.trace(m)


@CASES
def test_step_off_the_end_and_back_after_a_reset_learns_no_end(
    dc: Door, case: EndStep
) -> None:
    m = _reset_at_rest(dc, case)
    dc.steps(1, case.away).wait(3000).steps(1, -case.away).wait(AT_REST_MS)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.calibration[3:] == (False, False), dc.trace(m)


@CASES
def test_two_slow_steps_after_a_reset_show_a_stop_and_learn_no_end(
    dc: Door, case: EndStep
) -> None:
    """Two steps over half a second apart are shown as motion, as with both ends learned: the door
    is then off its end, and stopped."""
    m = _reset_at_rest(dc, case)
    dc.steps(2, case.away, 1000).wait(AT_REST_MS)
    assert dc.states(m) == [case.leaving, "STOPPED"], dc.trace(m)
    assert dc.calibration[3:] == (False, False), dc.trace(m)


@CASES
def test_command_after_a_step_at_rest_goes_out(dc: Door, case: EndStep) -> None:
    """The door is still at its end, so the command to the other end moves it."""
    _reset_at_rest(dc, case)
    dc.obstruction_sensor().steps(1, case.away).wait(AT_REST_MS)
    m = dc.mark()
    {"CLOSED": dc.close, "OPEN": dc.open}[case.other]()
    assert dc.actions(m) == [{"CLOSED": "CLOSE", "OPEN": "OPEN"}[case.other]], dc.trace(
        m
    )


@CASES
def test_full_moves_after_a_step_at_rest_learn_both_ends(
    dc: Door, case: EndStep
) -> None:
    """The next moves, slowing into their ends, learn both."""
    _reset_at_rest(dc, case)
    dc.steps(1, case.away).wait(AT_REST_MS)
    m = dc.mark()
    dc.soft_stop_steps(99, case.away).wait(AT_REST_MS)
    dc.soft_stop_steps(100, -case.away).wait(AT_REST_MS)
    assert dc.states(m) == [case.leaving, case.other, case.returning, case.end], (
        dc.trace(m)
    )
    assert dc.calibration == (
        min(0, 100 * case.away),
        max(0, 100 * case.away),
        0,
        True,
        True,
    )


@CASES
def test_settling_back_after_the_first_landing_does_not_learn_the_other_end(
    dc: Door, case: EndStep
) -> None:
    """The first full move after a reset lands, and later the door settles a step back: the end it
    landed at stays learned, and the step teaches nothing of the other one."""
    _reset_at_rest(dc, case)
    dc.soft_stop_steps(100, case.away).wait(AT_REST_MS)
    learned = dc.calibration
    m = dc.mark()
    dc.steps(1, -case.away).wait(AT_REST_MS)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.calibration[:2] == learned[:2]
    assert dc.calibration[3:] == learned[3:]
    assert learned[3] != learned[4]


@CASES
def test_settling_back_at_the_landing_still_learns_the_end(
    dc: Door, case: EndStep
) -> None:
    """The step back comes within the move, before the door is seen stopped."""
    _reset_at_rest(dc, case)
    m = dc.mark()
    dc.soft_stop_steps(100, case.away).wait(1000).steps(1, -case.away).wait(AT_REST_MS)
    assert dc.states(m) == [case.leaving, case.other], dc.trace(m)
    assert dc.calibration[3] != dc.calibration[4], dc.trace(m)


@CASES
def test_stop_in_the_first_steps_after_a_reset_shows_a_stop(
    dc: Door, case: EndStep
) -> None:
    """Four quick steps are a move, though not shown yet: a Stop goes out and stops it."""
    m = _reset_at_rest(dc, case)
    dc.steps(4, case.away, 100).stop().wait(AT_REST_MS)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.states(m) == ["STOPPED"], dc.trace(m)
    assert dc.calibration[3:] == (False, False), dc.trace(m)


@CASES
def test_three_quick_steps_into_an_end_learn_it_on_the_next_full_move(
    dc: Door, case: EndStep
) -> None:
    """Stopped three steps short of an end not learned yet, and then moved on into it: too short to
    tell from a wobble, so it teaches nothing. A full move into that end does."""
    _reset_at_rest(dc, case)
    dc.steps(97, case.away, 150).stop().wait(AT_REST_MS)
    assert dc.state == "STOPPED"
    m = dc.mark()
    dc.steps(3, case.away, 100).wait(AT_REST_MS)
    assert dc.states(m) == [], dc.trace(m)
    assert dc.calibration[3:] == (False, False), dc.trace(m)
    dc.soft_stop_steps(100, -case.away).wait(AT_REST_MS)
    dc.soft_stop_steps(100, case.away).wait(AT_REST_MS)
    assert dc.state == case.other, dc.trace(m)
    assert dc.calibration == (
        min(0, 100 * case.away),
        max(0, 100 * case.away),
        100 * case.away,
        True,
        True,
    )


def test_first_step_ever_learns_no_end(dc: Door) -> None:
    """A new board knows no state and no end."""
    dc.load(0, 0, 0, False, False)
    m = dc.mark()
    dc.steps(1, +1).wait(AT_REST_MS)
    assert dc.state == "STOPPED", dc.trace(m)
    assert dc.calibration[3:] == (False, False), dc.trace(m)


@CASES
@pytest.mark.parametrize("steps", [1, 2])
def test_steps_at_rest_after_a_reset_learn_no_end_security_plus(
    secplus: Door, case: EndStep, steps: int
) -> None:
    secplus.received(case.end)
    m = _reset_at_rest(secplus, case)
    secplus.received(case.end)
    secplus.steps(steps, case.away, 200).wait(AT_REST_MS)
    assert secplus.states(m) == [], secplus.trace(m)
    assert secplus.state == case.end
    assert secplus.calibration[3:] == (False, False), secplus.trace(m)


@CASES
def test_full_moves_after_a_step_at_rest_learn_both_ends_security_plus(
    secplus: Door, case: EndStep
) -> None:
    _reset_at_rest(secplus, case)
    secplus.received(case.end).steps(1, case.away).wait(AT_REST_MS)
    secplus.received(case.leaving).soft_stop_steps(99, case.away).received(case.other)
    secplus.wait(AT_REST_MS).received(case.returning)
    secplus.soft_stop_steps(100, -case.away).received(case.end).wait(AT_REST_MS)
    assert secplus.state == case.end
    assert secplus.calibration[2:] == (0, True, True), secplus.trace()


@CASES
def test_step_back_right_after_a_reset_at_the_landing_learns_no_end(
    secplus: Door, case: EndStep
) -> None:
    """The opener reports the end, and the reset comes before the encoder's stop: the full move's
    steps are not the step's that follows."""
    secplus.reverse(case.reverse).calibrated(at=case.at, reverse=case.reverse)
    secplus.received(case.end).wait(1000).received(case.leaving)
    secplus.soft_stop_steps(100, case.away).received(case.other).wait(500)
    m = secplus.mark()
    secplus.reset_calibration().steps(1, -case.away).wait(AT_REST_MS)
    assert secplus.calibration[3:] == (False, False), secplus.trace(m)
    assert secplus.state == case.other


@CASES
def test_step_off_the_first_end_learned_on_a_new_board_keeps_it(
    dc: Door, case: EndStep
) -> None:
    """The first full move ever learns one end: the door rests there, so a step off it is no motion,
    and the command to that end has nothing to do."""
    dc.reverse(case.reverse).load(0, 0, 0, False, False)
    dc.soft_stop_steps(100, -case.away).wait(AT_REST_MS)
    assert dc.state == case.end
    m = dc.mark()
    dc.steps(1, case.away).wait(AT_REST_MS)
    {"CLOSED": dc.close, "OPEN": dc.open}[case.end]()
    assert dc.states(m) == [], dc.trace(m)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.state == case.end
