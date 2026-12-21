"""A Stop right after a dry contact encoder door reached its end, before the stopped watchdog shows
the end. Tests marked known_bug are cases main gets wrong, written as the behaviour wanted."""

from __future__ import annotations

import pytest

from .door import Door, known_bug
from .test_encoder import END_STEPS, EndStep


@known_bug("https://github.com/ratgdo/esphome-ratgdo/issues/879")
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


@known_bug("https://github.com/ratgdo/esphome-ratgdo/issues/879")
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
