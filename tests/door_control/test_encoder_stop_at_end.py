"""A door command right after a dry contact encoder door reached its end, before the stopped watchdog
shows the end: the door has arrived once it has not moved for ARRIVED_MS there."""

from __future__ import annotations

import pytest

from .door import END_STEPS, Door, EndStep

# EncoderTracker::ARRIVED_MS
ARRIVED_MS = 500


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_right_after_reaching_an_end_sends_nothing(
    dc: Door, case: EndStep
) -> None:
    """A full move that slows into the end, a one-step bounce back 1 s after its last step and a
    Stop 500 ms later: the door is at rest at the end, and on a single-button opener a press would
    start it."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(100, -case.away).wait(1000)
    m = dc.mark()
    dc.steps(1, case.away).wait(500).stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_stop_one_second_after_reaching_an_end_sends_nothing(
    dc: Door, case: EndStep
) -> None:
    """No bounce: a Stop 1 s after the last step of a full move that slowed into the end."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(100, -case.away).wait(1000)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_a_stop_while_the_door_still_moves_at_its_end_is_sent(
    dc: Door, case: EndStep
) -> None:
    """The last step came just now: the door may be moving still."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(100, -case.away).wait(ARRIVED_MS - 10)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_a_stop_as_the_door_leaves_its_end_slowly_is_sent(
    dc: Door, case: EndStep
) -> None:
    """One step from the end, but on its way from it: it has not arrived."""
    dc.reverse(case.reverse)
    dc.calibrated(at=case.at)
    dc.steps(1, case.away).wait(700).steps(1, case.away).steps(1, -case.away)
    dc.wait(ARRIVED_MS + 100)
    assert dc.state == case.leaving, dc.trace()
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_a_stop_one_step_before_the_end_is_sent(dc: Door, case: EndStep) -> None:
    """In the long gap ahead of the last step the door still moves."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(99, -case.away).wait(1000)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


@pytest.mark.parametrize("case", END_STEPS)
def test_a_stop_past_the_learned_end_is_sent(dc: Door, case: EndStep) -> None:
    """In the long gap past the learned end the door may still move."""
    dc.reverse(case.reverse)
    dc.calibrated(at=100 - case.at)
    dc.soft_stop_steps(101, -case.away).wait(1000)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


def test_a_stop_at_rest_one_step_past_the_learned_end_is_sent_until_the_wait_ends(
    dc: Door,
) -> None:
    """A bounce taught the open end one step low, and the next open rests a step past it. The count
    cannot tell that from a door still creeping on: a Stop goes out until the stopped wait shows
    OPEN, which learns the end again."""
    dc.calibrated(at=0)
    dc.soft_stop_steps(100, +1).wait(1000).steps(1, -1).wait(12000)
    assert dc.calibration[:2] == (0, 99), dc.trace()
    dc.soft_stop_steps(99, -1).wait(12000)
    dc.soft_stop_steps(100, +1).wait(1000)
    m = dc.mark()
    dc.stop().wait(12000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


def test_a_close_one_step_before_the_open_end_closes_the_door(dc: Door) -> None:
    """One press would only stop the door that still opens: the Close goes out behind a STOP."""
    dc.obstruction_sensor().calibrated(at=0)
    dc.soft_stop_steps(99, +1).wait(1000)
    m = dc.mark()
    dc.close().wait(12000)
    assert dc.actions(m) == ["STOP", "CLOSE"], dc.trace(m)


def test_a_position_stop_one_step_before_the_end_teaches_no_end(dc: Door) -> None:
    """The move's STOP falls due in the long gap ahead of the last step: the ends stay, and the next
    full move ends CLOSED."""
    dc.durations(10, 10).calibrated(at=0)
    dc.position(0.95)
    dc.steps(99, +1, 85).wait(1500)
    assert dc.actions()[-1] == "STOP", dc.trace()
    dc.wait(12000)
    assert dc.state == "STOPPED", dc.trace()
    assert dc.calibration[:2] == (0, 100), dc.trace()
    dc.close()
    dc.soft_stop_steps(99, -1).wait(12000)
    assert dc.state == "CLOSED", dc.trace()


def test_a_close_right_after_the_door_opened_is_one_press(dc: Door) -> None:
    """No Stop goes ahead of it: the door is at rest."""
    dc.obstruction_sensor().calibrated(at=0)
    dc.soft_stop_steps(100, +1).wait(1000)
    m = dc.mark()
    dc.close().wait(700)
    dc.soft_stop_steps(100, -1).wait(12000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_a_move_right_after_the_door_opened_still_stops_at_its_position(
    dc: Door,
) -> None:
    """The stopped wait of the move before ends with the arrival: ending later, it would call off the
    new move's Stop."""
    dc.durations(10, 10).calibrated(at=0)
    dc.soft_stop_steps(100, +1).wait(4900)
    m = dc.mark()
    dc.position(0.5).wait(1000)
    dc.steps(60, -1, 100)
    assert dc.actions(m) == ["CLOSE", "STOP"], dc.trace(m)


def test_a_stop_at_the_end_calls_off_a_close_that_waits(dc: Door) -> None:
    """The Close sent a STOP and waits for the door to stop. A Stop once the door has come to rest at
    its end replaces the Close, which does not go out first."""
    dc.calibrated(at=0)
    dc.steps(99, +1, 100)
    m = dc.mark()
    dc.close().steps(1, +1, 100).wait(1000)
    dc.stop().wait(12000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)
