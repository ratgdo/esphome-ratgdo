"""Security+ 1.0: the last door command wins, whenever it comes and whatever the opener is like.

The door has one button, and which way it goes from STOPPED depends on how it moved last. So a press
can send it the wrong way, and a command can come while the result of a press is not reported yet.

The tests are the behaviour wanted, not how it is reached. Where main gets every case of a test wrong,
it is marked @known_bug.
"""

from __future__ import annotations

import pytest

from .door import SECPLUS1_STATUS, Door, known_bug, set_up
from .test_secplus1_emulated_close import FULL, SETTLED, FakeOpener
from .test_secplus1_open_then_close import (
    BUS_STEP,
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
OPENERS = [ToggleOpener, ReversingOpener]
# Before the first press is reported, while a second one waits for its release, and after both
GAPS_MS = [50, 300, 600, 900, 1200]

first_commands = pytest.mark.parametrize("first", [Door.open, Door.close, Door.toggle])
gaps = pytest.mark.parametrize("gap", GAPS_MS)
open_or_close = pytest.mark.parametrize(
    ("last", "wanted"), [(Door.open, "OPEN"), (Door.close, "CLOSED")]
)


def _opener(sp1: Door, model: type[ToggleOpener], start: str) -> ToggleOpener:
    position, direction = STARTS[start]
    return model(sp1, last_direction=direction, position=position)


def _opening(sp1: Door, model: type[ToggleOpener] = ToggleOpener) -> ToggleOpener:
    """The door has opened from half way for some seconds, and ratgdo shows it."""
    opener = model(sp1, last_direction=-1)
    sp1.open()
    opener.run(3000)
    opener.expect("OPENING", "OPENING", presses=1)
    return opener


def _stops_at(opener: ToggleOpener, target: float) -> None:
    """The door stops near target, and is shown near enough to tell it from a first move's target."""
    opener.ends("STOPPED")
    assert opener.position / FULL == pytest.approx(target, abs=0.2), opener.position
    shown = opener.sp1.door_position
    assert shown == pytest.approx(target, abs=0.1), opener.sp1.trace(opener.mark)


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
@open_or_close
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
    """A door the first command has not moved yet stays where it was."""
    sp1, start = opener.sp1, opener.state
    first(sp1)
    opener.run(gap)
    wanted = start if opener.state == start else "STOPPED"
    sp1.stop()
    opener.ends(wanted)


@pytest.fixture(
    params=[(Door.open, "OPENING", -1), (Door.close, "CLOSING", 1)],
    ids=["opening", "closing"],
)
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
@pytest.mark.parametrize("first", [Door.open, Door.close, Door.stop, Door.toggle])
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


@pytest.fixture(params=[1, -1], ids=["up", "down"])
def stopped(
    request: pytest.FixtureRequest, sp1: Door, model: type[ToggleOpener]
) -> ToggleOpener:
    """Each kind of opener, stopped half way after a move up or down, its durations known."""
    return model(sp1.durations(12, 12), last_direction=request.param)


@pytest.mark.parametrize("target", [0.2, 0.38, 0.62, 0.8])
def test_position_move_from_stopped_stops_there(
    stopped: ToggleOpener, target: float
) -> None:
    """Also when the first press sends the door the other way."""
    sp1 = stopped.sp1
    sp1.position(target)
    _stops_at(stopped, target)


class _ActsLate(ToggleOpener):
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


class SlowOpener(_ActsLate, ReversingOpener):
    pass


@open_or_close
def test_command_behind_a_stop_wins_with_a_slow_opener(
    sp1: Door, last, wanted: str
) -> None:
    """The door closes, and the Stop's press has not acted yet."""
    opener = SlowOpener(sp1)
    sp1.close()
    opener.run(5000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.stop()
    opener.run(50)
    last(sp1)
    opener.ends(wanted)


@pytest.mark.parametrize(
    "panel_0x37", [Door.panel_0x37, lambda door: door], ids=["0x37", "other"]
)
@pytest.mark.parametrize(
    "start",
    [
        "stopped-going-up",
        "stopped-going-down",
    ],
)
def test_door_that_turns_around_by_itself_is_left_alone(
    sp1: Door, model, start: str, panel_0x37
) -> None:
    """A Close is done once the door reports CLOSING: an obstruction that reverses it must not
    be answered with a press."""
    panel_0x37(sp1)
    opener = _opener(sp1, model, start)
    sp1.close()
    opener.run(3000)
    presses = opener.presses
    opener.expect("CLOSING", "CLOSING", presses)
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


@pytest.mark.parametrize("after", range(20, 500, 20))
def test_door_someone_stops_during_a_close_stays_stopped(sp1: Door, after: int) -> None:
    """The first press opens this door. Someone who stops it before the last report ahead of the
    second press wins; after that report ratgdo cannot know, and the press closes the door."""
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
    sp1.close()
    opener.run(100)
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("start", ["open", "stopped-going-up"])
def test_repeated_close_leaves_a_door_that_reversed_off_the_beam(
    sp1: Door, model, start: str
) -> None:
    """It reversed before CLOSING was reported: the second Close must not send it down again."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, start)
    sp1.close()
    opener.run(100)
    sp1.pin(True)
    sp1.close()
    opener.run(100)
    opener.expect("CLOSING", sp1.state, presses=1)
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("turns_after", [20, 100, 200])
def test_repeated_close_leaves_an_open_door_that_reversed_on_contact(
    sp1: Door, model, turns_after: int
) -> None:
    """The beam is clear. From OPEN the press can only have closed the door, so it reversed."""
    opener = _opener(sp1, model, "open")
    sp1.close()
    opener.run(turns_after)
    opener.expect("CLOSING", "OPEN", presses=1)
    opener.position = FULL - 3  # it had moved a few steps
    opener.reverse()
    sp1.close()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_repeated_close_is_not_sent_again_with_the_beam_blocked(sp1: Door) -> None:
    """The opener refuses to close, and reports nothing."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ToggleOpener, "open")
    opener.deaf = True
    sp1.close()
    opener.run(300)
    sp1.pin(True)
    sp1.close()
    opener.run(10000)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_close_seen_to_open_the_door_is_not_tried_again_with_the_beam_blocked(
    sp1: Door,
) -> None:
    """Stopped on a way down ratgdo saw, so it knows that the press opened the door."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ToggleOpener, "open")
    sp1.close()
    opener.run(4000)
    opener.wall_press()
    opener.run(1000)
    opener.expect("STOPPED", "STOPPED", presses=1)
    sp1.close()
    opener.run(100)
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_after", [850, 1000, 1100, 1450])
def test_beam_blocked_during_a_correction_leaves_the_door_stopped(
    sp1: Door, blocked_after: int
) -> None:
    """The first press opened the door and the second stopped it. Then the beam is blocked, so the
    third, which would close it, does not go out, also when it waits in the queue already."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ToggleOpener, "open")
    sp1.close()
    opener.run(4000)
    opener.wall_press()
    opener.run(1000)
    sp1.close()
    opener.run(blocked_after)
    opener.expect("STOPPED", sp1.state, presses=3)
    sp1.pin(True)
    opener.ends("STOPPED")
    assert opener.presses == 3, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_after", [20, 300, 500])
def test_beam_blocked_while_a_repeated_close_goes_out_leaves_the_door_stopped(
    sp1: Door, blocked_after: int
) -> None:
    """The door turned on contact, which looks like a press that went the wrong way: the repeated
    Close stops it, and its next press must not go out once the beam is blocked."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ToggleOpener, "stopped-going-up")
    sp1.close()
    opener.run(100)
    opener.reverse()
    opener.run(100)
    opener.expect("OPENING", "STOPPED", presses=1)
    sp1.close()
    opener.run(800)
    opener.expect("STOPPED", "OPENING", presses=2)
    opener.run(blocked_after)
    opener.expect("STOPPED", sp1.state, presses=2)
    sp1.pin(True)
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_after", [500, 3000, 4900])
def test_beam_blocked_in_the_closing_delay_of_a_repeated_close(
    sp1_delay: Door, blocked_after: int
) -> None:
    """The opener ignored the first press. ratgdo sends the Close again after its 2 second wait and
    another closing delay, and not into a beam blocked in between."""
    sp1_delay.obstruction_sensor()
    opener = _opener(sp1_delay, ToggleOpener, "open")
    opener.deaf = True
    sp1_delay.closing_delay(5).close()
    opener.run(5300)
    opener.expect("OPEN", "OPEN", presses=1)
    opener.deaf = False
    sp1_delay.close()
    opener.run(2000 + blocked_after - 300)
    opener.expect("OPEN", "OPEN", presses=1)
    sp1_delay.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1_delay.trace(opener.mark)


# With the beam blocked the door may open or be stopped by the user, and ratgdo sends nothing else


@pytest.mark.parametrize(
    "command",
    [
        Door.close,
        Door.toggle,
        lambda door: door.position(0.05),
        lambda door: door.position(0.9),
    ],
    ids=["close", "toggle", "position-down", "position-up"],
)
def test_opening_door_is_left_to_open_with_the_beam_blocked(
    sp1: Door, model, command
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opening(sp1, model)
    sp1.pin(True)
    command(sp1)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("gap", [100, 300, 500, 1000, 2500])
def test_second_close_leaves_an_opening_door_with_the_beam_blocked(
    sp1: Door, model, gap: int
) -> None:
    """The first Close's press opened it."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.close()
    opener.run(100)
    sp1.pin(True)
    opener.run(gap)
    sp1.close()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("start", ["open", "stopped-going-up", "stopped-going-down"])
@pytest.mark.parametrize(
    "command",
    [Door.close, Door.toggle, lambda door: door.position(0.05)],
    ids=["close", "toggle", "position"],
)
def test_door_at_rest_is_not_closed_with_the_beam_blocked(
    sp1: Door, model, start: str, command
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, start)
    opener.run(1000)
    where = opener.state
    sp1.pin(True)
    command(sp1)
    opener.ends(where)
    assert opener.presses == 0, sp1.trace(opener.mark)


@pytest.mark.parametrize("command", [Door.open, Door.toggle])
def test_closed_door_opens_with_the_beam_blocked(sp1: Door, model, command) -> None:
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, "closed")
    sp1.pin(True)
    command(sp1)
    opener.ends("OPEN")


def test_open_that_would_first_close_the_door_is_not_sent_with_the_beam_blocked(
    sp1: Door, model
) -> None:
    """Stopped on its way up: the press sends it down."""
    sp1.obstruction_sensor()
    opener = _stopped_after_leaving(sp1, model, "closed", 5000)
    presses = opener.presses
    sp1.pin(True)
    sp1.open()
    opener.ends("STOPPED")
    assert opener.presses == presses, sp1.trace(opener.mark)


def test_open_from_a_stop_going_down_is_sent_with_the_beam_blocked(sp1: Door) -> None:
    sp1.obstruction_sensor()
    opener = _stopped_after_leaving(sp1, ToggleOpener, "open", 4000)
    sp1.pin(True)
    sp1.open()
    opener.ends("OPEN")
    assert opener.presses == 3, sp1.trace(opener.mark)


def test_toggle_from_a_stop_is_not_sent_with_the_beam_blocked(sp1: Door) -> None:
    """Also where it would open the door."""
    sp1.obstruction_sensor()
    opener = _stopped_after_leaving(sp1, ToggleOpener, "open", 4000)
    sp1.pin(True)
    sp1.toggle()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_open_after_a_stop_that_turned_the_door_is_not_stopped_with_the_beam_blocked(
    sp1: Door,
) -> None:
    """The Stop turned the door, and its second press would stop the way up the user asked for."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ReversingOpener, "open")
    sp1.close()
    opener.run(4000)
    sp1.stop()
    opener.run(100)
    assert opener.state == "OPENING", sp1.trace(opener.mark)
    sp1.pin(True)
    sp1.open()
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("command", [Door.stop, Door.toggle])
def test_closing_door_is_stopped_with_the_beam_blocked(sp1: Door, command) -> None:
    """The opener has not turned it."""
    sp1.obstruction_sensor()
    opener = _opener(sp1, ToggleOpener, "open")
    sp1.close()
    opener.run(3000)
    sp1.pin(True)
    command(sp1)
    opener.ends("STOPPED")


@pytest.mark.parametrize("command", [Door.open, lambda door: door.position(0.8)])
@pytest.mark.parametrize("blocked_after", [50, 300, 600])
def test_open_that_first_closed_the_door_still_opens_it_with_the_beam_blocked(
    sp1: Door, model, command, blocked_after: int
) -> None:
    """The opener does not turn the door, so the next press has to."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, "stopped-going-up")
    command(sp1)
    opener.run(blocked_after)
    assert opener.state == "CLOSING", sp1.trace(opener.mark)
    sp1.pin(True)
    opener.run(2500)
    assert opener.state == "OPENING", sp1.trace(opener.mark)


@pytest.mark.parametrize("target", [0.2, 0.8])
def test_position_move_down_is_still_stopped_with_the_beam_blocked(
    sp1: Door, target: float
) -> None:
    """The opener does not turn the door, so without its STOP the move would close it."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, ToggleOpener, "open")
    sp1.position(target)
    opener.run(500)
    sp1.pin(True)
    _stops_at(opener, target)


@pytest.mark.parametrize("target", [0.2, 0.8])
def test_position_move_of_a_closing_door_does_not_close_it_with_the_beam_blocked(
    sp1: Door, model, target: float
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, "open")
    sp1.close()
    opener.run(5000)
    sp1.pin(True)
    sp1.position(target)
    opener.run(2000)
    assert opener.state != "CLOSING", sp1.trace(opener.mark)


def test_position_move_up_with_no_duration_known_leaves_an_open_to_go_on(
    sp1: Door, model
) -> None:
    """It is ignored, and the way it asks for is the way the Open's press sends the door."""
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.open()
    opener.run(300)
    sp1.position(0.8)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_position_move_to_where_an_opening_door_still_is_lets_it_open_with_the_beam_blocked(
    sp1: Door, model
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, "stopped-going-down")
    sp1.open()
    opener.run(300)
    sp1.pin(True)
    sp1.position(0.54)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_opening_door_is_stopped_by_the_user_with_the_beam_blocked(
    sp1: Door, model
) -> None:
    sp1.obstruction_sensor()
    opener = _opening(sp1, model)
    sp1.pin(True)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_position_stop_due_before_the_turn_is_reported_leaves_the_door_partway_up(
    sp1: Door, model
) -> None:
    """The door still reads CLOSING, so the STOP goes out: held back, it could let the door close."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, "open")
    sp1.position(0.5)
    opener.run(6000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.pin(True)
    opener.reverse()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_at", [1000, 2000, 4000])
def test_position_move_ratgdo_turned_up_is_not_stopped_with_the_beam_blocked(
    sp1: Door, blocked_at: int
) -> None:
    """The second press turned the door up. The STOP that ends the move is not a user's."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, ReversingOpener, "stopped-going-up")
    sp1.position(0.8)
    opener.run(blocked_at)
    assert opener.state == "OPENING", sp1.trace(opener.mark)
    presses = opener.presses
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == presses, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_at", [1000, 2000, 4000])
def test_user_stops_a_move_ratgdo_turned_up_with_the_beam_blocked(
    sp1: Door, blocked_at: int
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, ReversingOpener, "stopped-going-up")
    sp1.position(0.8)
    opener.run(blocked_at)
    sp1.pin(True)
    opener.run(500)
    opener.expect("OPENING", "OPENING", opener.presses)
    sp1.stop()
    opener.ends("STOPPED")


@pytest.mark.parametrize("turned_at", range(5000, 6000, 100))
def test_position_stop_already_queued_is_not_sent_once_the_beam_turned_the_door(
    sp1: Door, model, turned_at: int
) -> None:
    """The timer runs out about when the turn is reported: its STOP waits as the report comes."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, model, "open")
    sp1.position(0.5)
    opener.run(turned_at)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.pin(True)
    opener.run(10)
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize("blocked_after", [50, 100, 200, 400])
def test_position_stop_that_turned_the_door_is_not_repeated_with_the_beam_blocked(
    sp1: Door, blocked_after: int
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, ReversingOpener, "open")
    sp1.position(0.5)
    end = sp1.now + 15000
    while opener.presses < 2 and sp1.now < end:
        opener.run(10)
    assert opener.presses == 2, sp1.trace(opener.mark)
    opener.run(blocked_after)
    assert opener.state == "OPENING", sp1.trace(opener.mark)
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_close_works_again_once_the_beam_is_clear(sp1: Door, model) -> None:
    sp1.obstruction_sensor()
    opener = _opener(sp1, model, "open")
    sp1.pin(True)
    sp1.close()
    opener.run(3000)
    sp1.pin(False)
    opener.run(1000)
    opener.expect("OPEN", "OPEN", presses=0)
    sp1.close()
    opener.ends("CLOSED")


def test_position_move_down_turns_an_opening_door_with_the_beam_clear(
    sp1: Door, model
) -> None:
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opening(sp1, model)
    sp1.position(0.05)
    opener.run(3000)
    opener.expect("CLOSING", "CLOSING", presses=3)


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
    assert opener.presses <= 3, sp1.trace(opener.mark)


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
    """The press waits for the bus while the door reaches OPEN, so it can only close the door: an
    OPENING after it is a reversal."""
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


def _stopped_at_the_top(
    sp1: Door, model: type[ToggleOpener] = ToggleOpener
) -> ToggleOpener:
    """The door reached OPEN just before the Stop's press, so the press closes it."""
    opener = _opening(sp1, model)
    opener.position, opener.direction = FULL, 0
    sp1.stop()
    opener.run(100)
    opener.expect("CLOSING", "OPENING", presses=2)
    return opener


@pytest.mark.parametrize(
    ("model", "wanted"),
    [(ToggleOpener, "STOPPED"), (ReversingOpener, "OPEN")],
    ids=["stops", "reverses"],
)
def test_stop_that_sends_the_door_down_from_the_top_stops_it(
    sp1: Door, model: type[ToggleOpener], wanted: str
) -> None:
    opener = _stopped_at_the_top(sp1, model)
    opener.ends(wanted)
    assert opener.presses == 3, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", [0, 300, 600, 900, 1200])
def test_stop_near_the_top_never_closes_the_door_with_a_panel_that_polls_slowly(
    sp1: Door, after: int
) -> None:
    """A 0x37 panel's round brings the door status every 1.3 s. The Stop comes after the door has
    reached OPEN and before the poll that shows it."""
    opener = _opening(sp1.panel_0x37())
    opener.poll_ms, opener.ms = 1300, 0
    opener.position, opener.direction = FULL, 0
    opener.run(after)
    opener.expect("OPEN", "OPENING", presses=1)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.position > HALF, sp1.trace(opener.mark)


class TogglesLate(_ActsLate, ToggleOpener):
    LAG_MS = 500


@pytest.mark.parametrize("before_poll", [50, 100, 200])
@pytest.mark.parametrize("poll_ms", [POLL_MS, 1300])
def test_stop_at_the_top_stops_an_opener_that_reports_open_before_it_acts(
    sp1: Door, poll_ms: int, before_poll: int
) -> None:
    """The Stop's press goes out just before a poll, which the opener answers before it moves."""
    opener = _opening(sp1.panel_0x37(), TogglesLate)
    opener.poll_ms, opener.ms = poll_ms, 0
    opener.position, opener.direction = FULL, 0
    opener.run(poll_ms - before_poll)
    opener.expect("OPEN", "OPENING", presses=1)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.position > HALF, sp1.trace(opener.mark)


@pytest.mark.parametrize("before_poll", [50, 100, 200])
def test_stop_at_the_bottom_stops_an_opener_that_reports_closed_before_it_acts(
    sp1: Door, before_poll: int
) -> None:
    """The press then opens the door again."""
    opener = TogglesLate(sp1)
    sp1.close()
    opener.run(3000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.ms = 0
    opener.position, opener.direction = 0, 0
    opener.run(POLL_MS - before_poll)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.presses == 3, sp1.trace(opener.mark)


class LosesBytes(HeldPressOpener):
    """A byte of the wall panel garbles one of ratgdo's, so the opener drops it. Without its release a
    press is still held, and the opener does not see the next one."""

    lost = ""  # the next such byte does not reach the opener

    def _answer(self, byte: str, now: int) -> None:
        if byte == self.lost:
            self.lost = ""
            return
        super()._answer(byte, now)


class LosesBytesReversing(LosesBytes, ReversingOpener):
    pass


@pytest.fixture(params=[LosesBytes, LosesBytesReversing], ids=["stops", "reverses"])
def loses_bytes(request: pytest.FixtureRequest) -> type[LosesBytes]:
    return request.param


def _closing(sp1: Door, model: type[LosesBytes], poll_ms: int = POLL_MS) -> LosesBytes:
    """The door has closed from half way for some seconds, and the opener misses the next press."""
    opener = model(sp1, last_direction=1)
    opener.poll_ms = poll_ms
    sp1.close()
    opener.run(2000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.lost = "30"
    return opener


@pytest.mark.parametrize(
    ("panel", "poll_ms"),
    [(lambda door: door, 250), (lambda door: door, 750), (Door.panel_0x37, 1300)],
    ids=["fast", "slow", "0x37"],
)
def test_stop_whose_press_is_lost_stops_the_closing_door(
    sp1: Door, loses_bytes: type[LosesBytes], panel, poll_ms: int
) -> None:
    opener = _closing(panel(sp1), loses_bytes, poll_ms)
    sp1.stop()
    opener.ends("STOPPED")


def test_stop_of_a_position_move_whose_press_is_lost_stops_the_closing_door(
    sp1: Door, loses_bytes: type[LosesBytes]
) -> None:
    opener = loses_bytes(sp1.durations(12, 12), last_direction=-1, position=FULL)
    sp1.position(0.6)
    opener.run(1000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.lost = "30"
    opener.ends("STOPPED")


@pytest.mark.parametrize(
    ("model", "wanted"),
    [(LosesBytes, "STOPPED"), (LosesBytesReversing, "OPEN")],
    ids=["stops", "reverses"],
)
def test_stop_at_the_top_whose_release_is_lost_does_not_close_the_door(
    sp1: Door, model: type[LosesBytes], wanted: str
) -> None:
    """The Stop's first press sends the door down, and the opener takes the second as the same press."""
    opener = _opening(sp1, model)
    opener.position, opener.direction = FULL, 0
    opener.lost = "31"
    sp1.stop()
    opener.ends(wanted)


@pytest.mark.parametrize("after", [100, 1000, 1900])
def test_open_behind_a_stop_whose_press_is_lost_opens_the_door(
    sp1: Door, loses_bytes: type[LosesBytes], after: int
) -> None:
    opener = _closing(sp1, loses_bytes)
    sp1.stop()
    opener.run(after)
    sp1.open()
    opener.ends("OPEN")


class PanellessLosesBytes(FakeOpener):
    """ratgdo emulates the wall panel, and a byte of its own does not reach the opener."""

    lost = ""

    def _answer(self, byte: str, now: int) -> None:
        if byte == self.lost:
            self.lost = ""
            return
        super()._answer(byte, now)


@pytest.mark.parametrize("phase", range(0, 750, 50))
def test_open_behind_a_stop_whose_press_is_lost_opens_the_door_while_emulating(
    sp1_forced: Door, phase: int
) -> None:
    """The second press waits for a slot of the emulated panel."""
    opener = PanellessLosesBytes(sp1_forced)
    opener.position, opener.last_direction = HALF, 1
    sp1_forced.start_wall_panel_search()
    opener.bus(SETTLED)
    sp1_forced.close()
    opener.bus(2000 + phase)
    set_up(sp1_forced, (opener.state, sp1_forced.state) == ("CLOSING", "CLOSING"))
    opener.lost = "30"
    sp1_forced.stop()
    opener.bus(1000)
    set_up(sp1_forced, not opener.lost)
    sp1_forced.open()
    opener.bus(3 * TRAVEL_MS)
    assert (opener.state, sp1_forced.state) == ("OPEN", "OPEN"), sp1_forced.trace()


@pytest.mark.parametrize("after", [100, 1000, 1900])
def test_close_behind_a_stop_whose_press_is_lost_closes_the_door(
    sp1: Door, loses_bytes: type[LosesBytes], after: int
) -> None:
    opener = _closing(sp1, loses_bytes)
    sp1.stop()
    opener.run(after)
    sp1.close()
    opener.ends("CLOSED")


@pytest.mark.parametrize("after", [500, 1000, 1500])
def test_door_someone_stops_after_a_lost_stop_stays_stopped(
    sp1: Door, after: int
) -> None:
    opener = _closing(sp1, LosesBytes)
    sp1.stop()
    opener.run(after)
    opener.wall_press()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


class TogglesVeryLate(_ActsLate, ToggleOpener):
    LAG_MS = 1700


@pytest.mark.parametrize("phase", range(0, 1300, 100))
@pytest.mark.parametrize(
    ("panel", "poll_ms"),
    [(lambda door: door, 250), (Door.panel_0x37, 1300)],
    ids=["fast", "0x37"],
)
def test_stop_an_opener_acts_on_very_late_is_not_pressed_again(
    sp1: Door, panel, poll_ms: int, phase: int
) -> None:
    """A second press would start the door again."""
    opener = TogglesVeryLate(panel(sp1), last_direction=1)
    opener.poll_ms = poll_ms
    sp1.close()
    opener.run(4000 + phase)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_lost_stop_of_an_opening_door_does_not_stop_a_later_move(
    sp1: Door, loses_bytes: type[LosesBytes]
) -> None:
    """The door opens fully, and someone closes it from the wall."""
    opener = _opening(sp1, loses_bytes)
    opener.lost = "30"
    sp1.stop()
    opener.ends("OPEN")
    opener.wall_press()
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("phase", range(0, 1300, 100))
def test_open_behind_a_stop_wins_with_an_opener_that_acts_late(
    sp1: Door, phase: int
) -> None:
    """The stop is reported around the time ratgdo gives up on the first press."""
    opener = TogglesVeryLate(sp1.panel_0x37(), last_direction=1)
    opener.LAG_MS = 1100
    opener.poll_ms = 1300
    sp1.close()
    opener.run(4000 + phase)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.stop()
    opener.run(1000)
    sp1.open()
    opener.ends("OPEN")


def test_door_the_second_press_of_a_stop_turned_up_opens_with_the_beam_blocked(
    sp1: Door,
) -> None:
    """The first press is lost, and a third could close the door once it is open."""
    opener = _closing(sp1.obstruction_sensor(), LosesBytesReversing)
    sp1.pin(True)
    sp1.stop()
    opener.ends("OPEN")


@pytest.mark.parametrize("after", [1500, 1800, 1900, 2000])
def test_door_the_opener_turned_for_the_beam_is_not_stopped_by_the_second_press(
    sp1: Door, after: int
) -> None:
    """The Stop's press is lost, and the opener turns the door before the second one's status query,
    which is due after 2000 ms."""
    opener = _closing(sp1.panel_0x37().obstruction_sensor(), LosesBytes, 1300)
    opener.position = HALF
    sp1.stop()
    opener.run(after)
    set_up(sp1, opener.state == "CLOSING")
    sp1.pin(True)
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_opener_that_ignores_a_stop_gets_two_presses_at_most(sp1: Door) -> None:
    opener = _closing(sp1, LosesBytes)
    opener.deaf = True
    sp1.stop()
    opener.ends("CLOSED")
    assert opener.presses <= 3, sp1.trace(opener.mark)  # the Close's press too


def test_stop_whose_press_waits_while_the_door_opens_leaves_it_open(sp1: Door) -> None:
    """The bus is busy until after the opener has reported OPEN: the press could only close it."""
    opener = _opening(sp1)
    sp1.stop()
    opener.position, opener.direction = FULL, 0
    opener.run(2 * POLL_MS, busy=True)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_door_someone_stops_after_a_stop_turned_it_stays_stopped(sp1: Door) -> None:
    """The Stop's first press turned the closing door. Someone stops it while the second one waits
    for the bus, which would close it."""
    opener = ReversingOpener(sp1)
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.run(100)
    opener.expect("OPENING", "CLOSING", presses=2)
    opener.run(POLL_MS, busy=True)
    opener.wall_press()
    opener.run(2 * POLL_MS, busy=True)
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", [0, 300, 600, 900, 1200, 2000, 3000, 4000])
@open_or_close
def test_command_after_a_stop_that_sent_the_door_down_wins(
    sp1: Door, model, last, wanted: str, after: int
) -> None:
    opener = _stopped_at_the_top(sp1, model)
    opener.run(after)
    last(sp1)
    opener.ends(wanted)


def test_open_behind_a_stop_at_the_top_wins_if_someone_stops_the_door_first(
    sp1: Door,
) -> None:
    """The Stop's press sent the door down. Its second press waits for the bus as the wall button
    stops the door."""
    opener = _stopped_at_the_top(sp1)
    sp1.open()
    opener.run(400)
    set_up(sp1, sp1.state == "CLOSING")
    opener.wall_press()
    opener.run(2 * POLL_MS, busy=True)
    opener.expect("STOPPED", "STOPPED", presses=2)
    opener.ends("OPEN")


def test_position_behind_a_stop_at_the_top_wins_if_someone_stops_the_door_first(
    sp1: Door,
) -> None:
    opener = _stopped_at_the_top(sp1.durations(12, 12))
    sp1.position(0.5)
    opener.run(400)
    set_up(sp1, sp1.state == "CLOSING")
    opener.wall_press()
    opener.run(2 * POLL_MS, busy=True)
    opener.expect("STOPPED", "STOPPED", presses=2)
    _stops_at(opener, 0.5)


def test_open_behind_a_stop_at_the_top_opens_for_the_beam_on_a_busy_bus(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    """The Open has run out by the time the Stop's second press can go out. The opener has turned the
    door for the beam, and that press would stop it."""
    opener = _stopped_at_the_top(sp1.obstruction_sensor(), model)
    sp1.open()
    opener.run(2000, busy=True)
    sp1.pin(True)
    opener.reverse()
    opener.run(700, busy=True)
    opener.expect("OPENING", "OPENING", presses=2)
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_door_a_stop_turned_up_opens_with_the_beam_blocked(sp1: Door) -> None:
    """The beam is blocked before the Stop's second press, which could close the door once it is
    open."""
    opener = ReversingOpener(sp1.obstruction_sensor())
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.run(100)
    opener.expect("OPENING", "CLOSING", presses=2)
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("closed_for", [1000, 1500, 1750])
def test_stop_near_the_top_does_not_close_the_door_the_opener_turned_for_the_beam(
    sp1: Door, closed_for: int
) -> None:
    """The Stop's press is lost, and the opener turns the door for the beam. It is at the top before
    the panel's next poll shows that."""
    opener = LosesBytes(sp1.obstruction_sensor(), position=FULL)
    opener.poll_ms = 750
    sp1.close()
    opener.run(closed_for)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.lost = "30"
    sp1.stop()
    opener.run(50)
    sp1.pin(True)
    opener.reverse()
    opener.run(900)
    opener.expect("OPENING", "OPENING", presses=2)
    opener.position, opener.direction = FULL, 0
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_stop_pressed_again_stops_the_door_that_opens_with_the_beam_blocked(
    sp1: Door,
) -> None:
    """The first Stop turned the door up, and its second press was held back."""
    opener = ReversingOpener(sp1.obstruction_sensor())
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.run(100)
    sp1.pin(True)
    opener.run(1500)
    opener.expect("OPENING", "OPENING", presses=2)
    sp1.stop()
    opener.ends("STOPPED")
    assert opener.presses == 3, sp1.trace(opener.mark)


def test_stop_pressed_twice_before_the_door_shows_opening_lets_it_open_for_the_beam(
    sp1: Door,
) -> None:
    """The first Stop is still under way, so the second one sends nothing."""
    opener = ReversingOpener(sp1.obstruction_sensor())
    opener.poll_ms = 750
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.run(100)
    sp1.pin(True)
    opener.expect("OPENING", "CLOSING", presses=2)
    sp1.stop()
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_close_behind_a_stop_that_turned_the_door_wins_if_someone_stops_it_first(
    sp1: Door,
) -> None:
    """The Stop's second press waits for the bus as the wall button stops the door. The Close behind
    it must not be dropped with that press."""
    opener = ReversingOpener(sp1)
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.run(100)
    sp1.close()
    opener.run(400)
    set_up(sp1, sp1.state == "OPENING")
    opener.wall_press()
    opener.run(2 * POLL_MS, busy=True)
    opener.expect("STOPPED", "STOPPED", presses=2)
    opener.ends("CLOSED")


def test_stop_whose_press_waits_while_the_door_closes_leaves_it_closed(
    sp1: Door,
) -> None:
    """The press could only open it again."""
    opener = ToggleOpener(sp1)
    sp1.close()
    opener.run(3000)
    sp1.stop()
    opener.position, opener.direction = 0, 0
    opener.run(2 * POLL_MS, busy=True)
    opener.ends("CLOSED")
    assert opener.presses == 1, sp1.trace(opener.mark)


@open_or_close
def test_command_behind_a_stop_that_waits_while_the_door_opens_wins(
    sp1: Door, last, wanted: str
) -> None:
    opener = _opening(sp1)
    sp1.stop()
    last(sp1)
    opener.position, opener.direction = FULL, 0
    opener.run(2 * POLL_MS, busy=True)
    opener.ends(wanted)


def test_stop_that_sent_the_door_down_stops_it_with_the_beam_blocked(sp1: Door) -> None:
    opener = _stopped_at_the_top(sp1.obstruction_sensor())
    sp1.pin(True)
    opener.ends("STOPPED")


@pytest.mark.parametrize("after", [100, 200, 300, 400])
@pytest.mark.parametrize("wait", [200, 700, 1100])
def test_door_the_opener_turned_for_the_beam_is_not_sent_down_again(
    sp1: Door, after: int, wait: int
) -> None:
    """The Stop's press closes the open door, and the opener turns it for the beam before the second
    press. The panel's next poll would show that too late."""
    opener = _opening(sp1.panel_0x37().obstruction_sensor())
    opener.poll_ms, opener.ms = 1300, 0
    opener.position, opener.direction = FULL, 0
    opener.run(wait)
    sp1.stop()
    opener.run(100)
    opener.expect("CLOSING", "OPENING", presses=2)
    # The poll that shows it closing
    opener.ms = opener.poll_ms - BUS_STEP
    opener.run(after)
    sp1.pin(True)
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_door_someone_stops_after_a_stop_sent_it_down_stays_stopped(sp1: Door) -> None:
    """Their press comes while ratgdo's second one waits for the bus: it would open the door."""
    opener = _stopped_at_the_top(sp1)
    opener.run(POLL_MS, busy=True)
    opener.wall_press()
    opener.run(2 * POLL_MS, busy=True)
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_position_move_someone_turned_is_not_stopped(sp1: Door) -> None:
    """The first press opens this door. Someone stops it, then opens it: that move is theirs."""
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
    _stops_at(stopped, target)


@pytest.mark.parametrize("gap", [50, 300, 1000, 1900])
@pytest.mark.parametrize(
    "first",
    [Door.open, Door.close, lambda door: door.position(0.8)],
    ids=["open", "close", "position"],
)
@pytest.mark.parametrize("target", [0.46, 0.5, 0.54])
def test_position_move_to_where_the_door_still_is_ends_the_last_command(
    stopped: ToggleOpener, first, gap: int, target: float
) -> None:
    """Too near to move there, but the first command's press is out and takes the door away."""
    first(stopped.sp1)
    stopped.run(gap)
    stopped.sp1.position(target)
    _stops_at(stopped, target)


@pytest.mark.parametrize("gap", range(50, 2050, 200))
@pytest.mark.parametrize(
    ("first", "last"), [(0.8, 0.2), (0.2, 0.8)], ids=["up-then-down", "down-then-up"]
)
def test_second_position_move_stops_there(
    stopped: ToggleOpener, first: float, last: float, gap: int
) -> None:
    """The first move's presses stop and turn the door, and the second one's may have to as well."""
    sp1 = stopped.sp1
    sp1.position(first)
    stopped.run(gap)
    sp1.position(last)
    _stops_at(stopped, last)


@pytest.mark.parametrize("wall", range(100, 1500, 20))
def test_position_move_up_does_not_close_the_door(sp1: Door, model, wall: int) -> None:
    """Someone presses the wall button while ratgdo turns the door around."""
    opener = model(sp1.durations(12, 12), last_direction=1)
    sp1.position(0.8)
    opener.run(wall)
    opener.wall_press()
    opener.run(3 * TRAVEL_MS)
    assert opener.state != "CLOSED", sp1.trace(opener.mark)


def test_position_move_ended_at_the_wall_stops_no_later_move(sp1: Door, model) -> None:
    """Later someone closes the door, and it turns around off an obstruction."""
    opener = model(sp1.durations(12, 12), last_direction=-1)
    sp1.position(0.8)
    opener.run(1500)
    opener.wall_press()
    opener.run(5000)
    opener.expect("STOPPED", "STOPPED", presses=1)
    opener.wall_press()
    opener.run(1500)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.reverse()
    opener.ends("OPEN")


@pytest.mark.parametrize("stopped_at", range(300, 500, 50))
@pytest.mark.parametrize("closed_after", range(100, 400, 50))
def test_position_move_is_not_timed_for_a_turn_that_is_not_its_own(
    sp1: Door, stopped_at: int, closed_after: int
) -> None:
    """Someone stops and closes the door from the wall before it is shown opening, and it turns
    around off an obstruction. A STOP timed from there could close the door once it is open."""
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=-1)
    sp1.position(0.8)
    opener.run(stopped_at)
    opener.wall_press()
    opener.run(closed_after)
    opener.wall_press()
    opener.run(1000)
    opener.expect("CLOSING", "CLOSING", presses=1)
    opener.reverse()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


@pytest.mark.parametrize(
    ("command", "turns", "end"),
    [(Door.open, -1, "OPEN"), (Door.close, 1, "CLOSED")],
    ids=["open", "close"],
)
def test_press_held_until_the_door_is_there_already_is_made_good(
    sp1: Door, model, command, turns: int, end: str
) -> None:
    """The bus is busy while someone moves the door to the end asked for: the press then sends it away."""
    opener = model(sp1, last_direction=turns)
    command(sp1)
    opener.run(50, busy=True)
    opener.wall_press()
    opener.run(TRAVEL_MS, busy=True)
    opener.ends(end)


def test_close_that_replaces_an_unsent_open_closes(sp1: Door) -> None:
    """ratgdo saw the door go up, and missed a short move down from the wall since."""
    opener = _stopped_after_leaving(sp1, ToggleOpener, "closed", 5000)
    opener.last_direction = -1
    sp1.open()
    opener.run(50, busy=True)
    sp1.close()
    opener.ends("CLOSED")


def test_delayed_close_that_replaces_an_unsent_open_closes(sp1_delay: Door) -> None:
    """The same with a closing delay."""
    opener = _stopped_after_leaving(sp1_delay, ToggleOpener, "closed", 5000)
    opener.last_direction = -1
    sp1_delay.closing_delay(3).open()
    opener.run(50, busy=True)
    sp1_delay.close()
    opener.ends("CLOSED")


@pytest.mark.parametrize(
    ("start", "stopped_at", "end"),
    [("stopped-going-down", 300, "CLOSED"), ("stopped-going-up", 400, "OPEN")],
    ids=["up", "down"],
)
def test_position_move_stopped_before_it_is_shown_stops_no_later_move(
    sp1: Door, start: str, stopped_at: int, end: str
) -> None:
    """The first press moves the door, someone stops it at once, and then turns it from the wall."""
    opener = _opener(sp1.durations(12, 12), ToggleOpener, start)
    sp1.position(0.8)
    opener.run(stopped_at)
    opener.wall_press()
    opener.run(700)
    opener.expect("STOPPED", "STOPPED", presses=1)
    opener.wall_press()
    opener.ends(end)


def test_position_move_the_way_the_door_already_turns_stops_there(sp1: Door) -> None:
    """It takes no press of its own: the Open's second one has turned the closing door."""
    opener = ReversingOpener(sp1.durations(12, 12), last_direction=1)
    sp1.open()
    opener.run(800)
    sp1.position(0.8)
    _stops_at(opener, 0.8)


@pytest.mark.parametrize("asked_at", [1000, 1025, 1050])
def test_position_move_the_way_the_door_already_turns_is_not_stopped_with_the_beam_blocked(
    sp1: Door, asked_at: int
) -> None:
    """Asked between the two reports of the turn, it takes no press of its own."""
    sp1.obstruction_sensor().durations(12, 12)
    opener = _opener(sp1, ReversingOpener, "stopped-going-up")
    sp1.open()
    opener.run(asked_at)
    opener.expect("OPENING", "CLOSING", presses=2)
    sp1.position(0.8)
    opener.run(300)
    sp1.pin(True)
    opener.ends("OPEN")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize(
    "held", [Door.stop, lambda door: door.position(0.5)], ids=["stop", "position"]
)
def test_open_replaces_a_command_held_for_the_answer(sp1: Door, model, held) -> None:
    """Neither the held command nor a timer of it may touch the move that the first Open started."""
    sp1.durations(12, 12)
    opener = _opener(sp1, model, "closed")
    sp1.open()
    opener.run(100)
    opener.expect("OPENING", "CLOSED", presses=1)
    held(sp1)
    opener.run(50)
    sp1.open()
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_position_move_behind_an_ignored_press_goes_out_after_the_wait(
    sp1: Door,
) -> None:
    """The move is shorter than the wait, and must still stop at its target."""
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=1)
    opener.deaf = True
    sp1.toggle()
    opener.run(100)
    opener.deaf = False
    sp1.position(0.38)
    opener.ends("STOPPED")
    assert opener.position < HALF, "the move never went out"
    assert opener.position / FULL == pytest.approx(0.38, abs=0.15), opener.position


def test_position_move_given_up_shows_the_way_the_door_goes(sp1: Door) -> None:
    """The first press opens this door, and the blocked beam rules out a second one."""
    sp1.obstruction_sensor()
    opener = ToggleOpener(sp1.durations(12, 12), last_direction=-1)
    sp1.position(0.2)
    opener.run(100)
    sp1.pin(True)
    opener.run(2400)
    opener.expect("OPENING", "OPENING", presses=1)
    assert sp1.door_position >= 0.5, sp1.trace(opener.mark)
    opener.ends("OPEN")
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_command_whose_reports_stop_is_given_up(sp1: Door) -> None:
    """The second press, decided on the last report, stops the door. The third would go out long
    after it, and could move a door that did something else since."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(250)
    opener.expect("OPENING", "STOPPED", presses=1)
    sp1.run(5000)
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@pytest.mark.parametrize("after", [0, 20, 100, 180])
def test_close_just_after_the_door_reached_open_takes_one_press(
    sp1: Door, model, after: int
) -> None:
    """Its Stop goes out for a door that still reads OPENING, and sends it down: nothing to stop."""
    opener = _opening(sp1, model)
    opener.position, opener.direction = FULL, 0
    opener.run(after)
    opener.expect("OPEN", "OPENING", presses=1)
    sp1.close()
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_close_while_opening_leaves_a_door_someone_already_sent_down(sp1: Door) -> None:
    """The wall press after the Stop's closes the door, as the Close wants."""
    opener = _opening(sp1)
    sp1.close()
    opener.run(100)
    opener.expect("STOPPED", "OPENING", presses=2)
    opener.wall_press()
    opener.ends("CLOSED")
    assert opener.presses == 2, sp1.trace(opener.mark)


@known_bug(
    "A Close waiting behind its Stop goes out after the Stop has closed the door"
)
def test_door_someone_stops_after_a_close_was_met_stays_stopped(sp1: Door) -> None:
    """The door closed as asked, so stopping it afterwards is not undone."""
    opener = _opening(sp1)
    opener.position, opener.direction = FULL, 0
    sp1.close()
    opener.run(600)
    opener.expect("CLOSING", "CLOSING", presses=2)
    opener.wall_press()
    opener.ends("STOPPED")
    assert opener.presses == 2, sp1.trace(opener.mark)


def _stopped_after_leaving(
    sp1: Door, model: type[ToggleOpener], start: str, ms: int
) -> ToggleOpener:
    """The door left start for ms and was stopped, and ratgdo saw it."""
    opener = _opener(sp1, model, start)
    sp1.toggle()
    opener.run(ms)
    sp1.stop()
    opener.run(3000)
    # ReversingOpener takes three presses to close and stop
    opener.expect("STOPPED", "STOPPED", presses=opener.presses)
    return opener


@pytest.fixture(params=[("closed", 0.2), ("open", 0.8)], ids=["down", "up"])
def turned_back(request: pytest.FixtureRequest, sp1: Door) -> ToggleOpener:
    """A position move was just sent, back towards the end the door came from."""
    start, target = request.param
    opener = _stopped_after_leaving(sp1.durations(4.5, 4.5), ToggleOpener, start, 2300)
    sp1.position(target)
    return opener


@gaps
@open_or_close
def test_open_or_close_after_a_position_move_goes_to_the_end(
    turned_back: ToggleOpener, gap: int, last, wanted: str
) -> None:
    """Also when the new command comes before the move is reported."""
    turned_back.run(gap)
    last(turned_back.sp1)
    turned_back.ends(wanted)


@pytest.mark.parametrize(
    ("start", "last"),
    [
        pytest.param("open", Door.open, id="up"),
        pytest.param(
            "closed",
            Door.close,
            id="down",
            marks=known_bug("A Close can open a door that was stopped on its way down"),
        ),
    ],
)
def test_command_after_a_wall_move_ratgdo_missed(
    sp1: Door, model, start: str, last
) -> None:
    """Behind a 0x37 panel a door at rest is read every 10 s only, so a short move from the wall can
    go unseen. The door then goes the other way than the last move ratgdo saw suggests."""
    opener = _stopped_after_leaving(sp1, model, start, 5000)
    _, opener.last_direction = STARTS[start]
    last(sp1)
    opener.ends(start.upper())


class SlowPanel(ToggleOpener):
    """The wall panel asks for the door's status every 750 ms, as one that polls 0x38, 0x39 and 0x3A in turn."""

    poll_ms = 750


class SlowPanelReversing(SlowPanel, ReversingOpener):
    pass


class LateReports(SlowPanel):
    """The opener reports a change of the door only LAG_MS later."""

    LAG_MS = 300

    def __init__(
        self, door: Door, last_direction: int = 1, position: int = HALF
    ) -> None:
        self.changes = [(0, "STOPPED")]
        super().__init__(door, last_direction, position)

    def _answer(self, byte: str, now: int) -> None:
        if byte == "38":
            shown = [state for at, state in self.changes if at <= now - self.LAG_MS]
            self.sp1.rx(0x38, SECPLUS1_STATUS[shown[-1]])
            return
        super()._answer(byte, now)

    def bus(self, ms: int, *, busy: bool = False) -> LateReports:
        for _ in range(ms // BUS_STEP):
            super().bus(BUS_STEP, busy=busy)
            if self.state != self.changes[-1][1]:
                self.changes.append((self.sp1.now, self.state))
        return self


def _position_move_stops_partway(
    sp1: Door, panel: type[SlowPanel], last_direction: int, target: float, phase: int
) -> None:
    opener = panel(sp1.durations(12, 12), last_direction=last_direction)
    opener.ms = phase
    sp1.position(target)
    opener.ends("STOPPED")
    # Wider than _stops_at(): the reports come up to 750 ms late
    assert opener.position / FULL == pytest.approx(target, abs=0.25), opener.position
    # It left the middle, that way
    assert (opener.position - HALF) * (target - 0.5) > 0, opener.position


@pytest.mark.parametrize("phase", range(0, 200, 50))
@pytest.mark.parametrize(
    ("panel", "last_direction", "target"),
    [
        (SlowPanel, 1, 0.75),
        (SlowPanel, -1, 0.3),
        (SlowPanelReversing, -1, 0.3),
    ],
    ids=["up", "down", "down-reversing"],
)
def test_position_move_ratgdo_turned_on_a_first_stopped_report_stops_there(
    sp1: Door, panel: type[SlowPanel], last_direction: int, target: float, phase: int
) -> None:
    """The next report shows the door on its way, so none confirms STOPPED."""
    _position_move_stops_partway(sp1, panel, last_direction, target, phase)


@pytest.mark.parametrize("phase", [200, 500])
@pytest.mark.parametrize("panel", [SlowPanel, SlowPanelReversing])
@pytest.mark.parametrize("last_direction", [1, -1], ids=["came-up", "came-down"])
@pytest.mark.parametrize("target", [0.3, 0.75])
def test_position_move_with_a_panel_that_polls_slowly_stops_there(
    sp1: Door, panel: type[SlowPanel], last_direction: int, target: float, phase: int
) -> None:
    _position_move_stops_partway(sp1, panel, last_direction, target, phase)


@pytest.mark.parametrize("phase", range(0, 450, 50))
@pytest.mark.parametrize(
    ("last_direction", "target"), [(1, 0.75), (-1, 0.3)], ids=["up", "down"]
)
def test_position_move_with_an_opener_that_reports_late_stops_there(
    sp1: Door, last_direction: int, target: float, phase: int
) -> None:
    """The second STOPPED report comes after the press that turns the door."""
    _position_move_stops_partway(sp1, LateReports, last_direction, target, phase)


@pytest.mark.parametrize("phase", range(0, 750, 150))
def test_position_move_on_a_first_stopped_report_stops_there(
    sp1: Door, phase: int
) -> None:
    """Someone stops the closing door, and the move comes before a second report says so."""
    opener = SlowPanel(sp1.durations(12, 12), last_direction=1)
    sp1.close()
    opener.run(3000 + phase).wall_press()
    opener.run(750).expect("STOPPED", "CLOSING", presses=1)
    sp1.position(0.8)
    opener.ends("STOPPED")
    assert opener.position / FULL == pytest.approx(0.8, abs=0.25), opener.position


class SlowToggleOpener(_ActsLate):
    LAG_MS = 700


def test_position_move_to_where_a_slow_door_still_is_stops_partway(sp1: Door) -> None:
    """A STOP goes out on a first STOPPED report, and that report must not end the wait for its stop."""
    opener = SlowToggleOpener(sp1.durations(12, 12), last_direction=1)
    sp1.close()
    opener.run(300).wall_press()
    opener.run(200).expect("STOPPED", "STOPPED", presses=1)
    sp1.position(0.5)
    opener.ends("STOPPED")
    assert opener.presses == 3, sp1.trace(opener.mark)


class PanelAndEncoder(SlowPanel):
    """The door also has an encoder on its shaft, FULL steps from end to end."""

    def _move_to(self, now: int) -> None:
        before = self.position
        super()._move_to(now)
        turned = self.position - before
        self.sp1.steps(abs(turned), max(-1, min(turned, 1)), gap=0)


@pytest.mark.parametrize("phase", range(200, 750, 50))
def test_position_move_ratgdo_turned_stops_there_with_an_encoder(
    sp1_enc: Door, phase: int
) -> None:
    """The steps of the turned door are its own, however late the panel's polls report them."""
    d = sp1_enc.calibrated(opened=FULL, at=HALF)
    _position_move_stops_partway(d, PanelAndEncoder, 1, 0.75, phase)


@pytest.mark.parametrize("phase", range(0, 750, 150))
def test_a_door_ratgdo_opens_is_not_manual_with_an_encoder(
    sp1_enc: Door, phase: int
) -> None:
    """ratgdo also asks for the state itself after its press, between the panel's slow polls."""
    d = sp1_enc.calibrated(opened=FULL, at=0)
    opener = PanelAndEncoder(d, last_direction=-1, position=0)
    opener.run(phase + 3000)
    d.open()
    for _ in range(3500 // BUS_STEP):
        opener.run(BUS_STEP)
        # At every step: a report takes it back
        assert not d.manually_operated, d.trace()
    assert d.state == "OPENING", d.trace()
