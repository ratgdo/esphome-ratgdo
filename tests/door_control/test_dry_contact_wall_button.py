"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, with no effect on the door state or the presses sent."""

from __future__ import annotations

import pytest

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


@pytest.mark.parametrize("state", ["CLOSED", "OPENING", "OPEN", "CLOSING"])
def test_a_wall_press_changes_no_door_state_and_sends_nothing(
    dry: Door, state: str
) -> None:
    if state in ("CLOSED", "OPENING"):
        dry.close_limit(True)
        if state == "OPENING":
            dry.close_limit(False)
    else:
        dry.open_limit(True)
        if state == "CLOSING":
            dry.open_limit(False)
    assert dry.state == state
    m = dry.mark()
    dry.wall_button(True).wait(200).wall_button(False).wait(200)
    assert reports(dry, m) == [PRESSED, RELEASED]
    assert dry.state == state
    assert dry.states(m) == []
    assert dry.pins(m) == []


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
