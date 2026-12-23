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


@pytest.fixture
def wired(dry: Door) -> Door:
    """The opener's control line is wired and was seen idle since boot."""
    read(dry, False, 100)
    return dry


def test_a_wall_press_after_an_idle_boot_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    read(dry, False, 200)
    read(dry, True, 200)
    read(dry, False, 200)
    assert dry.reports(m, "button") == [RELEASED, PRESSED, RELEASED]
    assert dry.pins(m) == []
    assert dry.states(m) == []


def test_a_line_with_nothing_wired_to_it_is_not_reported(dry: Door) -> None:
    """With no voltage on it the line reads as if shorted, all the time."""
    dry.close_limit(True)
    m = dry.mark()
    read(dry, True, 1000)
    dry.open()
    read(dry, True, 2000)
    assert dry.reports(m, "button") == []


def test_a_wall_button_held_at_boot_is_reported_from_its_release(dry: Door) -> None:
    m = dry.mark()
    read(dry, True, 200)
    read(dry, False, 200)
    read(dry, True, 200)
    assert dry.reports(m, "button") == [RELEASED, PRESSED]


def assert_reported_after_the_debounce(d: Door, mark: int) -> None:
    """A press first read now is reported WALL_BUTTON_DEBOUNCE_MS later, no sooner."""
    d.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert d.reports(mark, "button") == []
    d.wait(1).wall_button(True)
    assert d.reports(mark, "button") == [PRESSED]


@pytest.mark.parametrize("start", [2**16 - 20, 2**16 + 1000, 2**32 - 20])
def test_a_wall_press_is_reported_on_time_past_a_16_bit_wrap(
    wired: Door, start: int
) -> None:
    """The read's time is kept in 16 bits: across a wrap of the low 16 bits of millis(), after one,
    and across a wrap of all 32."""
    wired.set_now(start)
    assert_reported_after_the_debounce(wired, wired.mark())


def test_a_bouncing_wall_press_is_reported_once(wired: Door) -> None:
    m = wired.mark()
    for pressed in (True, False, True, False):
        read(wired, pressed, 3 * LOOP_MS)
    read(wired, True, 200)
    for pressed in (False, True, False, True):
        read(wired, pressed, 3 * LOOP_MS)
    read(wired, False, 200)
    assert wired.reports(m, "button") == [PRESSED, RELEASED]


def test_a_bounce_right_after_the_report_is_debounced_too(wired: Door) -> None:
    m = wired.mark()
    assert_reported_after_the_debounce(wired, m)
    wired.wait(LOOP_MS).wall_button(False)
    assert wired.reports(m, "button") == [PRESSED]


def test_a_spike_on_the_line_is_not_reported(wired: Door) -> None:
    m = wired.mark()
    read(wired, True, WALL_BUTTON_DEBOUNCE_MS - LOOP_MS)
    read(wired, False, 200)
    assert wired.reports(m, "button") == []


def test_one_read_after_a_late_loop_is_not_reported(wired: Door) -> None:
    m = wired.mark()
    wired.wall_button(False).stall(1000).wall_button(True)
    assert wired.reports(m, "button") == []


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


def test_a_wall_press_at_closed_is_only_reported(wired: Door) -> None:
    wired.close_limit(True)
    assert_only_reported(wired, "CLOSED")


def test_a_wall_press_while_opening_is_only_reported(wired: Door) -> None:
    wired.close_limit(True).close_limit(False)
    assert_only_reported(wired, "OPENING")


def test_a_wall_press_at_open_is_only_reported(wired: Door) -> None:
    wired.open_limit(True)
    assert_only_reported(wired, "OPEN")


def test_a_wall_press_while_closing_is_only_reported(wired: Door) -> None:
    wired.open_limit(True).open_limit(False)
    assert_only_reported(wired, "CLOSING")


def test_a_wall_press_then_a_move_by_the_opener_sends_nothing_with_an_encoder(
    dc: Door,
) -> None:
    read(dc, False, 100)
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
def test_ratgdos_own_press_is_not_reported(wired: Door, shorted_ms: int) -> None:
    wired.close_limit(True)
    m = wired.mark()
    wired.open()
    read(wired, True, shorted_ms)
    read(wired, False, PRESS_RELEASE_MS + 200)
    assert wired.reports(m, "button") == []


def test_a_wall_press_held_past_ratgdos_press_is_reported(wired: Door) -> None:
    wired.close_limit(True)
    m = wired.mark()
    wired.open()
    read(wired, True, PRESS_MS + PRESS_RELEASE_MS)
    assert_reported_after_the_debounce(wired, m)


def test_a_pending_wall_press_is_discarded_when_ratgdo_transmits(wired: Door) -> None:
    wired.close_limit(True)
    m = wired.mark()
    wired.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1)
    # No input samples during the entire transmission: this must not keep the old debounce.
    wired.open().wait(PRESS_MS + PRESS_RELEASE_MS)
    assert_reported_after_the_debounce(wired, m)


def test_a_wall_press_released_during_ratgdos_press_is_reported_after(
    wired: Door,
) -> None:
    wired.close_limit(True)
    m = wired.mark()
    read(wired, True, 200)
    wired.open()
    read(wired, True, PRESS_MS)
    read(wired, False, PRESS_RELEASE_MS)
    assert wired.reports(m, "button") == [PRESSED]
    read(wired, False, 200)
    assert wired.reports(m, "button") == [PRESSED, RELEASED]
