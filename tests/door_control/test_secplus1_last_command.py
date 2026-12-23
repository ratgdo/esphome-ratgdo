"""Security+ 1.0: the last door command wins, whenever it comes and whatever the opener is like.

The door has one button, and which way it goes from STOPPED depends on how it moved last. So a press
can send it the wrong way, and a command can come while the result of a press is not reported yet.

The openers and commands are combined, and main gets some of the combinations wrong. Those are listed
in secplus1_known_bugs.txt, which conftest.py marks known_bug. A fix removes the lines of the cases it
makes pass. The tests are the behaviour wanted, not how it is reached.
"""

from __future__ import annotations

import pytest

from .door import Door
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
    "stopped-going-up": (HALF, 1),
    "stopped-going-down": (HALF, -1),
    "open": (FULL, 1),
    "closed": (0, -1),
}
OPENERS = [ToggleOpener, HeldPressOpener, ReversingOpener]
# Before the first press is reported, while a second one waits for its release, and after both
GAPS_MS = [50, 300, 600, 900, 1200]

first_commands = pytest.mark.parametrize("first", [Door.open, Door.close, Door.toggle])
gaps = pytest.mark.parametrize("gap", GAPS_MS)


def _opener(sp1: Door, model: type[ToggleOpener], start: str) -> ToggleOpener:
    position, direction = STARTS[start]
    return model(sp1, last_direction=direction, position=position)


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
    opener.ends(wanted)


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
    moving.ends(wanted)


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
@pytest.mark.parametrize("target", [0.2, 0.38, 0.62, 0.8])
def test_position_move_from_stopped_stops_there(
    sp1: Door, model, target: float, last_direction: int
) -> None:
    """Also when the first press sends the door the other way: its STOP is timed again."""
    opener = model(sp1.durations(12, 12), last_direction=last_direction)
    sp1.position(target)
    opener.ends("STOPPED")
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


def _slow_opener_stopping(sp1: Door) -> SlowOpener:
    """It closes, and the Stop's press has not acted yet."""
    opener = SlowOpener(sp1)
    sp1.close()
    opener.run(5000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.stop()
    opener.run(50)
    return opener


def test_open_behind_a_stop_wins_with_a_slow_opener(sp1: Door) -> None:
    opener = _slow_opener_stopping(sp1)
    sp1.open()
    opener.ends("OPEN")


def test_close_behind_a_stop_wins_with_a_slow_opener(sp1: Door) -> None:
    opener = _slow_opener_stopping(sp1)
    sp1.close()
    opener.ends("CLOSED")


@pytest.mark.parametrize(
    "panel_0x37", [Door.panel_0x37, lambda door: door], ids=["0x37", "other"]
)
def test_door_that_turns_around_by_itself_is_left_alone(
    sp1: Door, model, panel_0x37
) -> None:
    """A Close is done once the door reports CLOSING: an obstruction that reverses it must not
    be answered with a press."""
    panel_0x37(sp1)
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.close()
    opener.run(3000)
    # An assert, as the Close going the wrong way is a known bug of its own
    assert (opener.state, sp1.state) == ("CLOSING", "CLOSING"), sp1.trace(opener.mark)
    presses = opener.presses
    opener.reverse()
    opener.ends("OPEN")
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
    opener.position = FULL - 3
    opener.reverse()
    opener.ends("OPEN")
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
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 3, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", range(20, 740, 20))
def test_door_someone_stops_during_a_close_stays_stopped(sp1: Door, after: int) -> None:
    """The first press opens this door, and the second one goes out only after a report that still
    shows it opening: a wall press that stops the door before that report wins."""
    opener = _opener(sp1, ToggleOpener, "stopped-going-down")
    sp1.close()
    opener.run(POLL_MS)
    opener.expect("OPENING", "STOPPED", presses=1)
    opener.run(after)
    opener.wall_press()
    opener.ends("STOPPED")


def test_close_is_not_tried_again_with_the_beam_blocked(sp1: Door, model) -> None:
    """The first press opens this door. With something in the way it is left to open."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.pin(True)
    sp1.close()
    opener.ends("OPEN")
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
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


class OnlyClosesFromStopped(ToggleOpener):
    def _toggle(self, now: int) -> None:
        self.last_direction = 1
        super()._toggle(now)


def test_a_command_takes_three_presses_at_most(sp1: Door) -> None:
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


def test_press_that_goes_out_at_open_is_the_only_one(sp1: Door) -> None:
    """What a press can do is known when it goes out, not when it is queued: this one waits for the
    bus while the door reaches OPEN, so an OPENING after it is a reversal."""
    opener = _opener(sp1, ToggleOpener, "stopped-going-up")
    opener.run(20, busy=True)
    sp1.close()
    opener.run(20, busy=True)
    opener.position = FULL
    opener.run(2 * POLL_MS, busy=True)
    opener.expect("OPEN", "OPEN", presses=0)
    opener.run(100)
    opener.expect("CLOSING", "OPEN", presses=1)
    opener.position = FULL - 3
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("left", [1, 2])
def test_close_from_near_the_top_closes(sp1: Door, left: int) -> None:
    """The first press opens this door, and it reaches OPEN while the second one waits."""
    opener = ToggleOpener(sp1, last_direction=-1, position=FULL - left)
    sp1.close()
    opener.run(20)
    opener.expect("OPENING", "STOPPED", presses=1)
    opener.next_step_at = sp1.now + 300
    opener.ends("CLOSED")


def test_stop_that_sends_the_door_down_from_the_top_stops_it(sp1: Door) -> None:
    """The door reached OPEN just before the Stop's press, so the press closes it."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.open()
    opener.run(3000)
    opener.expect("OPENING", "OPENING", presses=1)
    opener.position, opener.direction = FULL, 0
    sp1.stop()
    opener.run(100)
    opener.expect("CLOSING", "OPENING", presses=2)
    opener.ends("STOPPED")


def test_position_move_someone_turned_is_not_stopped(sp1: Door) -> None:
    """The first press opens this door and the second waits. Someone stops the door in that time,
    then opens it: no STOP of the move is left."""
    sp1.panel_0x37()
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=-1)
    sp1.position(0.2)
    opener.run(POLL_MS)
    opener.expect("OPENING", "OPENING", presses=1)
    opener.wall_press()
    opener.run(20000)
    opener.expect("STOPPED", "STOPPED", presses=1)
    opener.last_direction = -1
    opener.wall_press()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_position_move_that_went_the_wrong_way_is_not_stopped(sp1: Door) -> None:
    """The first press opens this door, and the opener ignores the second one."""
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=-1)
    sp1.position(0.2)
    opener.run(100)
    opener.deaf = True
    opener.run(3000)
    opener.deaf = False
    opener.ends("OPEN")


@pytest.fixture(params=[1, -1], ids=["up", "down"])
def stopped(
    request: pytest.FixtureRequest, sp1: Door, model: type[ToggleOpener]
) -> ToggleOpener:
    """Each kind of opener, stopped half way after a move up or down, its durations known."""
    return model(sp1.durations(12, 12), last_direction=request.param)


@gaps
@pytest.mark.parametrize(
    "first",
    [Door.open, Door.close, Door.toggle, lambda door: door.position(0.3)],
    ids=["open", "close", "toggle", "position"],
)
@pytest.mark.parametrize("target", [0.1, 0.9])
def test_position_move_after_a_command_stops_there(
    stopped: ToggleOpener, first, gap: int, target: float
) -> None:
    """Whatever the first command's press did to the door by then."""
    first(stopped.sp1)
    stopped.run(gap)
    stopped.sp1.position(target)
    stopped.ends("STOPPED")
    assert stopped.position / FULL == pytest.approx(target, abs=0.2), stopped.position


def test_position_move_behind_an_ignored_press_goes_out_after_the_wait(
    sp1: Door,
) -> None:
    """The move is shorter than the wait, and its STOP is timed only once it starts."""
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=1)
    opener.deaf = True
    sp1.toggle()
    opener.run(100)
    opener.deaf = False
    sp1.position(0.38)
    opener.ends("STOPPED")
    assert opener.position / FULL == pytest.approx(0.38, abs=0.15), opener.position


def test_position_move_given_up_shows_the_way_the_door_goes(sp1: Door) -> None:
    """The first press opens this door, and the blocked beam rules out a second one."""
    sp1.obstruction_sensor()
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=-1)
    sp1.pin(True)
    sp1.position(0.2)
    opener.run(2500)
    opener.expect("OPENING", "OPENING", presses=1)
    assert sp1.door_position >= 0.5, sp1.trace(opener.mark)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_command_whose_reports_stop_is_given_up(sp1: Door) -> None:
    """A press long after the last report could move a door that did something else since."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(250)
    opener.expect("OPENING", "STOPPED", presses=1)
    sp1.run(5000)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", [20, 100, 180])
def test_close_just_after_the_door_reached_open_takes_one_press(
    sp1: Door, model, after: int
) -> None:
    """Its Stop goes out for a door that still reads OPENING, and sends it down: nothing to stop."""
    opener = model(sp1, last_direction=-1)
    sp1.open()
    opener.run(3000)
    opener.expect("OPENING", "OPENING", presses=1)
    opener.position, opener.direction = FULL, 0
    opener.run(after)
    opener.expect("OPEN", "OPENING", presses=1)
    sp1.close()
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_close_while_opening_leaves_a_door_someone_already_sent_down(sp1: Door) -> None:
    """The wall press after the Stop's closes the door, as the Close wants."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.open()
    opener.run(3000)
    opener.expect("OPENING", "OPENING", presses=1)
    sp1.close()
    opener.run(100)
    opener.expect("STOPPED", "OPENING", presses=2)
    opener.wall_press()
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_door_someone_stops_after_a_close_was_met_stays_stopped(sp1: Door) -> None:
    """The Close no longer waits for the door to stop, so it is not sent at this one."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.open()
    opener.run(3000)
    opener.position, opener.direction = FULL, 0
    sp1.close()
    opener.run(600)
    opener.expect("CLOSING", "CLOSING", presses=2)
    opener.wall_press()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@gaps
@pytest.mark.parametrize(
    ("last", "wanted"), [(Door.open, "OPEN"), (Door.close, "CLOSED")]
)
@pytest.mark.parametrize(
    ("start", "first", "target"),
    [("closed", Door.open, 0.2), ("open", Door.close, 0.8)],
    ids=["down", "up"],
)
def test_open_or_close_after_a_position_move_goes_to_the_end(  # noqa: PLR0913, PLR0917
    sp1: Door, start: str, first, target: float, gap: int, last, wanted: str
) -> None:
    """The door was seen moving, so the move's STOP is timed from its press. It goes with the move,
    also when the new command comes before the move is reported."""
    opener = _opener(sp1.durations(4.5, 4.5), ToggleOpener, start)
    first(sp1)
    opener.run(2300)
    sp1.stop()
    opener.run(2000)
    opener.expect("STOPPED", "STOPPED", presses=2)
    sp1.position(target)
    opener.run(gap)
    last(sp1)
    opener.ends(wanted)


@pytest.mark.parametrize(
    ("start", "first", "way", "last", "wanted"),
    [
        ("open", Door.close, 1, Door.open, "OPEN"),
        ("closed", Door.open, -1, Door.close, "CLOSED"),
    ],
    ids=["up", "down"],
)
def test_command_after_a_wall_move_ratgdo_missed(  # noqa: PLR0913, PLR0917
    sp1: Door, model, start: str, first, way: int, last, wanted: str
) -> None:
    """Behind a 0x37 panel a door at rest is read every 10 s only, so a short move from the wall can
    go unseen. The door then goes the other way than the last move ratgdo saw suggests."""
    opener = _opener(sp1, model, start)
    first(sp1)
    opener.run(5000)
    sp1.stop()
    opener.run(3000)
    opener.expect("STOPPED", "STOPPED", presses=opener.presses)
    opener.last_direction = way
    last(sp1)
    opener.ends(wanted)
