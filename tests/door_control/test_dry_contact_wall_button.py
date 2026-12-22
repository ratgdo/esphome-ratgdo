"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, with no effect on the door state or the presses sent."""

from __future__ import annotations

from .door import PRESS_MS, PRESS_RELEASE_MS, Door

PRESSED = "button PRESSED"
RELEASED = "button RELEASED"


def reports(d: Door, mark: int) -> list[str]:
    return [e.text for e in d.since(mark, "received") if e.text.startswith("button")]


def test_a_wall_press_is_reported_once(dry: Door) -> None:
    m = dry.mark()
    dry.wall_button(False)
    dry.wall_button(True).wait(20).wall_button(True).wait(20).wall_button(False)
    assert reports(dry, m) == [PRESSED, RELEASED]


def assert_only_reported(d: Door, state: str) -> None:
    """A wall press with the door in state is reported, and does nothing else."""
    assert d.state == state
    m = d.mark()
    d.wall_button(True).wait(200).wall_button(False).wait(200)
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


def test_ratgdos_own_press_is_not_reported(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open().wall_button(True)
    dry.wait(PRESS_MS).wall_button(True).wall_button(False)
    dry.wait(PRESS_RELEASE_MS).wall_button(False)
    assert reports(dry, m) == []


def test_a_wall_press_in_the_release_gap_is_reported_when_it_ends(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open().wait(PRESS_MS + PRESS_RELEASE_MS // 2).wall_button(True)
    assert reports(dry, m) == []
    dry.wait(PRESS_RELEASE_MS).wall_button(True)
    assert reports(dry, m) == [PRESSED]


def test_a_wall_press_released_during_ratgdos_press_is_reported_after(
    dry: Door,
) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.wall_button(True).open().wall_button(True)
    dry.wait(PRESS_MS).wall_button(False)
    assert reports(dry, m) == [PRESSED]
    dry.wait(PRESS_RELEASE_MS).wall_button(False)
    assert reports(dry, m) == [PRESSED, RELEASED]
