"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, with no effect on the door state or the presses sent."""

from __future__ import annotations

import pytest

from .door import PRESS_MS, PRESS_RELEASE_MS, WALL_BUTTON_DEBOUNCE_MS, Door

PRESSED = "button PRESSED"
RELEASED = "button RELEASED"
LOOP_MS = 10


def reports(d: Door, mark: int) -> list[str]:
    return [e.text for e in d.since(mark, "received") if e.text.startswith("button")]


def read(d: Door, pressed: bool, ms: int) -> None:
    """The control line reads the same on every main loop for ms."""
    for _ in range(ms // LOOP_MS):
        d.wall_button(pressed).wait(LOOP_MS)


def test_an_idle_line_at_boot_is_not_reported(dry: Door) -> None:
    m = dry.mark()
    read(dry, False, 200)
    assert reports(dry, m) == []
    assert dry.pins(m) == []
    assert dry.states(m) == []


def test_a_wall_press_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    read(dry, False, 200)
    read(dry, True, 200)
    read(dry, False, 200)
    assert reports(dry, m) == [PRESSED, RELEASED]


def test_a_wall_press_is_reported_after_the_debounce(dry: Door) -> None:
    m = dry.mark()
    dry.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(1).wall_button(True)
    assert reports(dry, m) == [PRESSED]


@pytest.mark.parametrize("start", [2**16 - 20, 2**16 + 1000, 2**32 - 20])
def test_a_wall_press_is_reported_on_time_past_a_16_bit_wrap(
    dry: Door, start: int
) -> None:
    """The read's time is kept in 16 bits: a press is still reported exactly WALL_BUTTON_DEBOUNCE_MS
    after it is first read, before, after or across a wrap of the low 16 bits of millis()."""
    dry.set_now(start)
    m = dry.mark()
    dry.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(1).wall_button(True)
    assert reports(dry, m) == [PRESSED]


def test_a_bouncing_wall_press_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    for pressed in (True, False, True, False):
        read(dry, pressed, 3 * LOOP_MS)
    read(dry, True, 200)
    for pressed in (False, True, False, True):
        read(dry, pressed, 3 * LOOP_MS)
    read(dry, False, 200)
    assert reports(dry, m) == [PRESSED, RELEASED]


def test_a_spike_on_the_line_is_not_reported(dry: Door) -> None:
    m = dry.mark()
    read(dry, True, WALL_BUTTON_DEBOUNCE_MS - LOOP_MS)
    read(dry, False, 200)
    assert reports(dry, m) == []


def test_one_read_after_a_late_loop_is_not_reported(dry: Door) -> None:
    m = dry.mark()
    dry.wall_button(False).stall(1000).wall_button(True)
    assert reports(dry, m) == []


def assert_only_reported(d: Door, state: str) -> None:
    """A wall press with the door in state is reported, and does nothing else."""
    assert d.state == state
    m = d.mark()
    read(d, True, 200)
    read(d, False, 200)
    assert reports(d, m) == [PRESSED, RELEASED]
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


def test_ratgdos_own_press_is_not_reported(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, PRESS_MS)
    read(dry, False, PRESS_RELEASE_MS + 200)
    assert reports(dry, m) == []


def test_a_line_slow_to_recover_from_ratgdos_press_is_not_reported(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    read(dry, False, 200)
    assert reports(dry, m) == []


def test_a_wall_press_held_past_ratgdos_press_is_reported(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    dry.wall_button(True)
    assert reports(dry, m) == []
    dry.wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(1).wall_button(True)
    assert reports(dry, m) == [PRESSED]


def test_a_pending_wall_press_is_discarded_when_ratgdo_transmits(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.wall_button(True).wait(WALL_BUTTON_DEBOUNCE_MS - 1)
    # No input samples during the entire transmission: this must not keep the old debounce.
    dry.open().wait(PRESS_MS + PRESS_RELEASE_MS).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(WALL_BUTTON_DEBOUNCE_MS - 1).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(1).wall_button(True)
    assert reports(dry, m) == [PRESSED]


def test_a_wall_press_released_during_ratgdos_press_is_reported_after(
    dry: Door,
) -> None:
    dry.close_limit(True)
    m = dry.mark()
    read(dry, True, 200)
    dry.open()
    read(dry, True, PRESS_MS)
    read(dry, False, PRESS_RELEASE_MS)
    assert reports(dry, m) == [PRESSED]
    read(dry, False, 200)
    assert reports(dry, m) == [PRESSED, RELEASED]
