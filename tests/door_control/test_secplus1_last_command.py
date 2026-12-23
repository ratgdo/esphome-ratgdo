"""Security+ 1.0: the last door command wins, whenever it comes and whatever the opener is like.

The door has one button, and which way it goes from STOPPED is not known. A command sets a goal, and
each change the opener reports either meets it or takes one more press. A command that comes while a
press is out waits for the report of what that press did.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door, known_bug
from .test_secplus1_emulated_close import FULL, SETTLED, FakeOpener
from .test_secplus1_open_then_close import (
    POLL_MS,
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


commands = pytest.mark.parametrize(
    "first", [Door.open, Door.close, Door.stop, Door.toggle]
)


@pytest.fixture(params=[(Door.open, "OPENING", -1), (Door.close, "CLOSING", 1)])
def moving(
    request: pytest.FixtureRequest, sp1: Door, model: type[ToggleOpener]
) -> ToggleOpener:
    """Each kind of opener, moving either way for some seconds."""
    start, state, last_direction = request.param
    opener = model(sp1, last_direction=last_direction)
    start(sp1)
    opener.run(3000)
    opener.expect(state, state, presses=1)
    return opener


@gaps
@commands
@pytest.mark.parametrize(
    ("last", "wanted"),
    [(Door.open, "OPEN"), (Door.close, "CLOSED"), (Door.stop, "STOPPED")],
)
def test_last_command_wins_while_the_door_moves(
    moving: ToggleOpener, first, gap: int, last, wanted: str
) -> None:
    sp1 = moving.sp1
    first(sp1)
    moving.run(gap)
    last(sp1)
    moving.run(3 * TRAVEL_MS)
    assert (moving.state, sp1.state) == (wanted, wanted), sp1.trace(moving.mark)


@pytest.mark.parametrize(
    ("command", "state", "last_direction", "end"),
    [(Door.open, "OPENING", -1, "OPEN"), (Door.close, "CLOSING", 1, "CLOSED")],
)
def test_command_the_moving_door_follows_sends_nothing_after_a_sync(
    sp1: Door, command, state: str, last_direction: int, end: str
) -> None:
    """A Sync forgets the protocol's door state until the next poll, but not DoorControl's."""
    opener = ToggleOpener(sp1, last_direction=last_direction)
    command(sp1)
    opener.run(3000)
    opener.expect(state, state, presses=1)
    sp1.start_wall_panel_search()
    command(sp1)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, opener.presses) == (end, 1), sp1.trace(opener.mark)


@pytest.mark.parametrize("last_direction", [1, -1])
@pytest.mark.parametrize("target", [0.2, 0.8])
def test_position_move_from_stopped_stops_there(
    sp1: Door, target: float, last_direction: int
) -> None:
    """Also when the first press sends the door the other way: its STOP is timed again."""
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=last_direction)
    sp1.position(target)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("STOPPED", "STOPPED"), sp1.trace(opener.mark)
    assert opener.position / FULL == pytest.approx(target, abs=0.2), opener.position
    assert sp1.door_position == pytest.approx(target, abs=0.1), sp1.trace(opener.mark)


class SlowOpener(ReversingOpener):
    """Acts on a press only a while later."""

    LAG_MS = 1100
    due: tuple[int, ...] = ()

    def _toggle(self, now: int) -> None:
        self.due = (*self.due, now + self.LAG_MS)

    def _move_to(self, now: int) -> None:
        acts = [at for at in self.due if at <= now]
        self.due = self.due[len(acts) :]
        for _ in acts:
            super()._toggle(now)
        super()._move_to(now)


@known_bug("DoorControl drops what waits behind a STOP 2 s after it")
@pytest.mark.parametrize(
    ("last", "wanted"), [(Door.open, "OPEN"), (Door.close, "CLOSED")]
)
def test_last_command_behind_a_stop_wins_with_a_slow_opener(
    sp1: Door, last, wanted: str
) -> None:
    opener = SlowOpener(sp1)
    sp1.close()
    opener.run(5000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.stop()
    opener.run(50)
    last(sp1)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == (wanted, wanted), sp1.trace(opener.mark)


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


def test_door_that_turns_around_before_closing_is_reported_is_left_alone(
    sp1: Door, model
) -> None:
    """From OPEN a press can only close the door, so an OPENING that follows is a reversal."""
    opener = _opener(sp1, model, "open")
    sp1.close()
    opener.run(100)
    opener.expect("CLOSING", "OPEN", presses=1)
    # It had moved a few steps when it hit something
    opener.position, opener.direction = FULL - 3, 1
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("hit_after", [100, 200])
def test_door_stopped_going_up_that_turns_around_is_left_alone(
    sp1: Door, model, hit_after: int
) -> None:
    """It was seen opening, so the press sent it down: an OPENING that follows is a reversal."""
    opener = _opener(sp1, model, "closed")
    sp1.open()
    opener.run(4000)
    sp1.stop()
    opener.run(2000)
    opener.expect("STOPPED", "STOPPED", presses=2)
    sp1.close()
    opener.run(hit_after)
    opener.expect("CLOSING", "STOPPED", presses=3)
    opener.direction = 1
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", range(20, 500, 20))
def test_door_someone_stops_during_a_close_stays_stopped(sp1: Door, after: int) -> None:
    """The first press opens this door, and its second one waits for the release. A wall press
    that stops the door in that time wins."""
    opener = _opener(sp1, ToggleOpener, "stopped-going-down")
    sp1.close()
    opener.run(POLL_MS)
    opener.expect("OPENING", "STOPPED", presses=1)
    opener.run(after)
    opener._toggle(sp1.now)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("STOPPED", "STOPPED"), sp1.trace(opener.mark)


def test_close_is_not_tried_again_with_the_beam_blocked(sp1: Door, model) -> None:
    """The first press opens this door. With something in the way it is left to open."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.pin(True)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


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
