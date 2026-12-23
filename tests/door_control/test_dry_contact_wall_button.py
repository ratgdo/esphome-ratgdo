"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, with no effect on the door state or the presses sent."""

from __future__ import annotations

import pytest

from .door import PRESS_MS, PRESS_RELEASE_MS, WALL_BUTTON_DEBOUNCE_MS, Door

PRESSED = "button PRESSED"
RELEASED = "button RELEASED"
LOOP_MS = 10


def read(d: Door, pressed: bool, ms: int) -> None:
    """The control line reads the same on every main loop for ms."""
    for _ in range(ms // LOOP_MS):
        d.wall_button(pressed).wait(LOOP_MS)


def test_a_wall_press_after_an_idle_boot_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    read(dry, False, 200)
    read(dry, True, 200)
    read(dry, False, 200)
    assert dry.reports(m, "button") == [PRESSED, RELEASED]
    assert dry.pins(m) == []
    assert dry.states(m) == []


def assert_reported_after_the_debounce(d: Door, mark: int) -> None:
    """A press first read now is reported WALL_BUTTON_DEBOUNCE_MS later, no sooner."""
    d.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert d.reports(mark, "button") == []
    d.wait(1).wall_button(True)
    assert d.reports(mark, "button") == [PRESSED]


@pytest.mark.parametrize("start", [2**16 - 20, 2**16 + 1000, 2**32 - 20])
def test_a_wall_press_is_reported_on_time_past_a_16_bit_wrap(
    dry: Door, start: int
) -> None:
    """The read's time is kept in 16 bits: across a wrap of the low 16 bits of millis(), after one,
    and across a wrap of all 32."""
    dry.set_now(start)
    assert_reported_after_the_debounce(dry, dry.mark())


def test_a_bouncing_wall_press_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    for pressed in (True, False, True, False):
        read(dry, pressed, 3 * LOOP_MS)
    read(dry, True, 200)
    for pressed in (False, True, False, True):
        read(dry, pressed, 3 * LOOP_MS)
    read(dry, False, 200)
    assert dry.reports(m, "button") == [PRESSED, RELEASED]


def test_a_bounce_right_after_the_report_is_debounced_too(dry: Door) -> None:
    m = dry.mark()
    assert_reported_after_the_debounce(dry, m)
    dry.wait(LOOP_MS).wall_button(False)
    assert dry.reports(m, "button") == [PRESSED]


def test_a_spike_on_the_line_is_not_reported(dry: Door) -> None:
    m = dry.mark()
    read(dry, True, WALL_BUTTON_DEBOUNCE_MS - LOOP_MS)
    read(dry, False, 200)
    assert dry.reports(m, "button") == []


def test_one_read_after_a_late_loop_is_not_reported(dry: Door) -> None:
    m = dry.mark()
    dry.wall_button(False).stall(1000).wall_button(True)
    assert dry.reports(m, "button") == []


def assert_only_reported(d: Door, state: str) -> None:
    """A wall press with the door in state is reported, and does nothing else."""
    assert d.state == state
    m = d.mark()
    read(d, True, 200)
    read(d, False, 200)
    assert d.reports(m, "button") == [PRESSED, RELEASED]
    assert d.state == state
    assert d.states(m) == []
    assert d.pins(m) == []


def test_a_wall_press_at_closed_is_only_reported(dry: Door) -> None:
    dry.close_limit(True)
    assert_only_reported(dry, "CLOSED")


def test_a_wall_press_while_opening_is_only_reported(dry: Door) -> None:
    dry.close_limit(True).close_limit(False)
    assert_only_reported(dry, "OPENING")


def test_a_wall_press_at_open_is_only_reported(dry: Door) -> None:
    dry.open_limit(True)
    assert_only_reported(dry, "OPEN")


def test_a_wall_press_while_closing_is_only_reported(dry: Door) -> None:
    dry.open_limit(True).open_limit(False)
    assert_only_reported(dry, "CLOSING")


def test_a_wall_press_then_a_move_by_the_opener_sends_nothing_with_an_encoder(
    dc: Door,
) -> None:
    dc.calibrated(at=0)
    assert_only_reported(dc, "CLOSED")
    m = dc.mark()
    dc.soft_stop_steps(100, +1).wait(12000)
    assert dc.states(m) == ["OPENING", "OPEN"], dc.trace(m)
    assert dc.actions(m) == []
    assert dc.pins(m) == []


@pytest.mark.parametrize(
    "shorted_ms",
    [PRESS_MS, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS],
    ids=["released", "slow to recover"],
)
def test_ratgdos_own_press_is_not_reported(dry: Door, shorted_ms: int) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, shorted_ms)
    read(dry, False, PRESS_RELEASE_MS + 200)
    assert dry.reports(m, "button") == []


def test_a_wall_press_held_past_ratgdos_press_is_reported(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    assert_reported_after_the_debounce(dry, m)


def test_a_pending_wall_press_is_discarded_when_ratgdo_transmits(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1)
    # No input samples during the entire transmission: this must not keep the old debounce.
    dry.open().wait(PRESS_MS + PRESS_RELEASE_MS)
    assert_reported_after_the_debounce(dry, m)


def test_a_wall_press_released_during_ratgdos_press_is_reported_after(
    dry: Door,
) -> None:
    dry.close_limit(True)
    m = dry.mark()
    read(dry, True, 200)
    dry.open()
    read(dry, True, PRESS_MS)
    read(dry, False, PRESS_RELEASE_MS)
    assert dry.reports(m, "button") == [PRESSED]
    read(dry, False, 200)
    assert dry.reports(m, "button") == [PRESSED, RELEASED]
