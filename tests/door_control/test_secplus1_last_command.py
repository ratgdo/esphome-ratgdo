"""Security+ 1.0: the last door command wins, whenever it comes and whatever the opener is like.

The door has one button, and which way it goes from STOPPED is not known. A command sets a goal, and
each change the opener reports either meets it or takes one more press. A command that comes while a
press is out waits for the report of what that press did.
"""

from __future__ import annotations

import pytest

from .door import Door
from .test_secplus1_emulated_close import FULL, SETTLED, FakeOpener
from .test_secplus1_open_then_close import (
    TRAVEL_MS,
    HeldPressOpener,
    ReversingOpener,
    ToggleOpener,
)

HALF = FULL // 2
# The door before the commands: position and the way it moved last
STARTS = {
    "stopped-going-up": ("STOPPED", HALF, 1),
    "stopped-going-down": ("STOPPED", HALF, -1),
    "open": ("OPEN", FULL, 1),
    "closed": ("CLOSED", 0, -1),
}
OPENERS = [ToggleOpener, HeldPressOpener, ReversingOpener]
# Before the first press is reported, while a second one waits for its release, and after both
GAPS_MS = [50, 300, 600, 900, 1200]

first_commands = pytest.mark.parametrize("first", [Door.open, Door.close, Door.toggle])
gaps = pytest.mark.parametrize("gap", GAPS_MS)


def _opener(sp1: Door, model: type[ToggleOpener], start: str) -> ToggleOpener:
    state, position, direction = STARTS[start]
    opener = model(sp1, last_direction=direction)
    opener.position = position
    sp1.opener(state)
    opener.mark = sp1.mark()
    return opener


@pytest.fixture(params=OPENERS)
def model(request: pytest.FixtureRequest) -> type[ToggleOpener]:
    return request.param


@pytest.fixture(params=STARTS)
def opener(
    request: pytest.FixtureRequest, sp1: Door, model: type[ToggleOpener]
) -> ToggleOpener:
    """Each kind of opener, from each start."""
    return _opener(sp1, model, request.param)


@gaps
@first_commands
@pytest.mark.parametrize(
    ("last", "wanted"), [(Door.open, "OPEN"), (Door.close, "CLOSED")]
)
def test_last_open_or_close_wins(
    opener: ToggleOpener, first, gap: int, last, wanted: str
) -> None:
    sp1 = opener.sp1
    first(sp1)
    opener.run(gap)
    last(sp1)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == (wanted, wanted), sp1.trace(opener.mark)


@gaps
@first_commands
def test_last_stop_wins(opener: ToggleOpener, first, gap: int) -> None:
    """A door the first command did not move stays where it was."""
    sp1, start = opener.sp1, opener.state
    first(sp1)
    opener.run(gap)
    sp1.stop()
    opener.run(3 * TRAVEL_MS)
    assert opener.state in ("STOPPED", start), sp1.trace(opener.mark)
    assert sp1.state == opener.state, sp1.trace(opener.mark)


@pytest.mark.parametrize("panel_0x37", [Door.panel_0x37, lambda door: door])
def test_door_that_turns_around_by_itself_is_left_alone(
    sp1: Door, model, panel_0x37
) -> None:
    """A Close is done once the door reports CLOSING: an obstruction that reverses it must not
    be answered with a press."""
    panel_0x37(sp1)
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.close()
    opener.run(3000)
    opener.expect("CLOSING", "CLOSING", presses=opener.presses)
    presses = opener.presses
    opener.direction = 1
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == presses, sp1.trace(opener.mark)


@pytest.mark.parametrize("command", [Door.open, Door.close])
def test_opener_that_ignores_the_press_gets_no_more(sp1: Door, command) -> None:
    opener = _opener(sp1, ToggleOpener, "stopped-going-up")
    opener.deaf = True
    command(sp1)
    opener.run(10000)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_command_behind_an_ignored_press_goes_out_after_the_wait(sp1: Door) -> None:
    opener = _opener(sp1, ToggleOpener, "open")
    opener.deaf = True
    sp1.toggle()
    opener.run(100)
    opener.deaf = False
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 2, sp1.trace(opener.mark)


class OnlyClosesFromStopped(ToggleOpener):
    def _toggle(self, now: int) -> None:
        self.last_direction = 1
        super()._toggle(now)
        self.last_direction = 1


def test_a_goal_takes_three_presses_at_most(sp1: Door) -> None:
    """An opener that never opens from STOPPED must not be toggled for ever."""
    opener = _opener(sp1, OnlyClosesFromStopped, "stopped-going-up")
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert opener.presses == 3, sp1.trace(opener.mark)


@gaps
@pytest.mark.parametrize("last_direction", [1, -1])
def test_last_close_wins_with_wall_panel_emulation(
    sp1_forced: Door, last_direction: int, gap: int
) -> None:
    """Bytes go out only every 250 ms."""
    opener = FakeOpener(sp1_forced)
    opener.position, opener.last_direction = HALF, last_direction
    sp1_forced.start_wall_panel_search()
    opener.bus(SETTLED)
    sp1_forced.open()
    opener.bus(gap)
    sp1_forced.close()
    opener.bus(3 * TRAVEL_MS)
    assert (opener.state, sp1_forced.state) == ("CLOSED", "CLOSED"), sp1_forced.trace()
