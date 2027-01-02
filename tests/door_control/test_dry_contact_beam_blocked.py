"""Dry contact with the beam blocked (AGENTS.md): the door may open, and the user may stop it. No press
goes out that could close it, and ratgdo stops only a door that closes."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door

Command = Callable[[Door], Door]


def move_down(door: Door) -> Door:
    return door.position(0.05)


def move_up(door: Door) -> Door:
    return door.position(0.95)


def at_open(door: Door) -> Door:
    return door.open_limit(True).wait(1000)


def at_closed(door: Door) -> Door:
    return door.close_limit(True).wait(1000)


def opening(door: Door) -> Door:
    return at_closed(door).close_limit(False).wait(4000)


def closing(door: Door) -> Door:
    return at_open(door).open_limit(False).wait(4000)


def stopped_going_up(door: Door) -> Door:
    return opening(door).stop().wait(3000)


def stopped_going_down(door: Door) -> Door:
    return closing(door).stop().wait(3000)


def ready(door: Door, start: Command) -> int:
    """A 12 s door brought to start, then the beam is blocked. Returns the mark from there."""
    start(door.durations(12, 12).obstruction_sensor())
    door.pin(True)
    return door.mark()


@pytest.mark.parametrize("command", [Door.close, Door.toggle, move_down, move_up])
def test_opening_door_is_left_to_open(dry: Door, command: Command) -> None:
    m = ready(dry, opening)
    command(dry).wait(3000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)
    assert not dry.timer_pending("door_control_expiry"), dry.trace(m)


@pytest.mark.parametrize("start", [at_open, stopped_going_up, stopped_going_down])
@pytest.mark.parametrize("command", [Door.close, Door.toggle, move_down])
@pytest.mark.parametrize("outputs", [False, True], ids=["button", "outputs"])
def test_door_at_rest_is_not_closed(
    dry: Door, start: Command, command: Command, outputs: bool
) -> None:
    dry.discrete_pins(outputs)
    m = ready(dry, start)
    state = dry.state
    command(dry).wait(3000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.state == state, dry.trace(m)
    assert not dry.timer_pending("move_to_position"), dry.trace(m)


@pytest.mark.parametrize("command", [Door.open, Door.toggle, move_up])
def test_closed_door_opens(dry: Door, command: Command) -> None:
    m = ready(dry, at_closed)
    command(dry)
    assert len(dry.actions(m)) == 1, dry.trace(m)


def test_open_from_a_stop_going_down_is_sent(dry: Door) -> None:
    m = ready(dry, stopped_going_down)
    dry.open()
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_open_from_a_stop_going_up_is_not_sent(dry: Door) -> None:
    """The one button would send it down."""
    m = ready(dry, stopped_going_up)
    dry.open().wait(3000)
    assert dry.actions(m) == [], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_open_output_opens_from_a_stop_going_up(dry: Door) -> None:
    dry.discrete_pins()
    m = ready(dry, stopped_going_up)
    dry.open()
    assert dry.actions(m) == ["OPEN"], dry.trace(m)


def test_an_open_not_sent_is_not_run_again(dry: Door) -> None:
    """An opener a press while closing reverses takes two presses to open from here: with the first not
    sent, the second does not come either."""
    dry.press_while_closing("Reverses")
    ready(dry, stopped_going_up)
    dry.open().wait(3000)
    assert not dry.timer_pending("command_rerun"), dry.trace()


@pytest.mark.parametrize(
    ("start", "command"),
    [(stopped_going_up, Door.open), (stopped_going_down, Door.close)],
)
def test_a_refused_command_does_not_go_out_after_the_closing_delay(
    dry_delay: Door, start: Command, command: Command
) -> None:
    """On an opener a press while closing reverses, its first press alone would send the door the other
    way, also once the beam is clear."""
    start(dry_delay.durations(12, 12).obstruction_sensor())
    dry_delay.press_while_closing("Reverses").closing_delay(5).pin(True)
    m = dry_delay.mark()
    command(dry_delay).wait(1000).pin(False).wait(8000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def closing_with_the_beam_blocked(door: Door) -> Door:
    """Blocked before the close: that break is not taken as the opener's reversal."""
    return at_open(door).pin(True).open_limit(False).wait(1000)


@pytest.mark.parametrize("command", [Door.stop, Door.toggle, Door.open])
def test_closing_door_is_stopped(dry: Door, command: Command) -> None:
    closing_with_the_beam_blocked(dry.durations(12, 12).obstruction_sensor())
    assert (dry.state, dry.obstruction) == ("CLOSING", "OBSTRUCTED"), dry.trace()
    m = dry.mark()
    command(dry)
    assert len(dry.actions(m)) == 1, dry.trace(m)


@pytest.mark.parametrize("command", [Door.stop, Door.toggle])
def test_door_taken_to_have_reversed_is_stopped(dry: Door, command: Command) -> None:
    """It reads OPENING, but nothing shows that the opener reacted: it may still close."""
    m = ready(dry, closing)
    assert dry.state == "OPENING", dry.trace(m)
    command(dry)
    assert len(dry.actions(m)) == 1, dry.trace(m)


def test_toggle_does_not_stop_a_door_that_opens_after_it_closed_all_the_same(
    dry: Door,
) -> None:
    """The opener ignored the beam and closed the door. Opened at the wall later, with the beam still blocked,
    it is on its way up."""
    m = ready(dry, closing)
    assert dry.state == "OPENING", dry.trace(m)
    dry.close_limit(True).wait(5000).close_limit(False).wait(2000)
    assert (dry.state, dry.obstruction) == ("OPENING", "OBSTRUCTED"), dry.trace(m)
    dry.toggle().wait(1000)
    assert dry.actions(m) == [], dry.trace(m)


def test_user_stops_an_opening_door(dry: Door) -> None:
    m = ready(dry, opening)
    dry.stop().wait(3000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_users_stop_that_waits_for_the_press_is_sent(dry: Door) -> None:
    m = ready(dry, at_closed)
    dry.open().close_limit(False).wait(200).stop().wait(3000)
    assert dry.actions(m) == ["OPEN", "STOP"], dry.trace(m)


@pytest.mark.parametrize("command", [Door.close, move_down])
def test_stop_for_another_command_is_checked_as_it_goes_out(
    dry: Door, command: Command
) -> None:
    """It waits for the Open's press to release, and the beam is blocked meanwhile."""
    at_closed(dry.durations(12, 12).obstruction_sensor())
    m = dry.mark()
    dry.open().close_limit(False).wait(200)
    command(dry).wait(100).pin(True).wait(3000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)
    assert not dry.timer_pending("door_control_expiry"), dry.trace(m)


def test_move_up_is_not_ended(dry: Door) -> None:
    """The STOP that ends a move to a position is not the user's: the door opens fully."""
    at_closed(dry.durations(12, 12).obstruction_sensor())
    m = dry.mark()
    dry.position(0.5).close_limit(False).wait(2000).pin(True).wait(8000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_move_up_is_not_ended_after_a_close_was_refused(dry: Door) -> None:
    """The Close replaced the move, so its STOP does not come once the beam is clear either."""
    at_closed(dry.durations(12, 12).obstruction_sensor())
    m = dry.mark()
    dry.position(0.5).close_limit(False).wait(2000).pin(True)
    dry.close().wait(500).pin(False).wait(8000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)


def test_move_down_is_still_ended(dry: Door) -> None:
    """The opener does not turn the door, so without its STOP the move would close it."""
    at_open(dry.durations(12, 12).obstruction_sensor())
    m = dry.mark()
    dry.position(0.5).pin(True).open_limit(False).wait(5000)
    assert (dry.state, dry.obstruction) == ("CLOSING", "OBSTRUCTED"), dry.trace(m)
    dry.wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)


def test_close_held_back_by_the_closing_delay_is_checked_as_it_goes_out(
    dry_delay: Door,
) -> None:
    at_open(dry_delay.closing_delay(5).obstruction_sensor())
    m = dry_delay.mark()
    dry_delay.close().wait(2000).pin(True).wait(5000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


@pytest.mark.parametrize("command", [Door.close, move_down])
def test_close_works_again_once_the_beam_is_clear(dry: Door, command: Command) -> None:
    m = ready(dry, at_open)
    command(dry).wait(1000).pin(False)
    command(dry)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)


# With an encoder, in both counting directions


@pytest.fixture(params=[False, True], ids=["forward", "reversed"])
def dc(dc: Door, request: pytest.FixtureRequest) -> Door:
    return dc.reverse_counting() if request.param else dc


def half_open(door: Door, direction: int) -> Door:
    """At rest at half open, where the door came to going direction, with the beam blocked."""
    door.durations(12, 12).obstruction_sensor().calibrated(at=50 - 10 * direction)
    return door.steps(10, direction, 100).wait(6000).pin(True)


@pytest.mark.parametrize("direction", [1, -1])
@pytest.mark.parametrize("command", [Door.close, Door.toggle, move_down])
def test_encoder_door_at_rest_is_not_closed(
    dc: Door, direction: int, command: Command
) -> None:
    half_open(dc, direction)
    m = dc.mark()
    command(dc).wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


def test_encoder_door_that_went_down_opens(dc: Door) -> None:
    half_open(dc, -1)
    m = dc.mark()
    dc.open()
    assert dc.actions(m) == ["OPEN"], dc.trace(m)


def test_encoder_door_that_went_up_is_not_sent_down_by_an_open(dc: Door) -> None:
    half_open(dc, 1)
    m = dc.mark()
    dc.open().wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("back", [1, 2])
def test_encoder_door_that_settled_back_is_not_sent_down_by_an_open(
    dc: Door, back: int
) -> None:
    """A step or two down as it stops, or at rest, do not make it a door that went down."""
    dc.durations(12, 12).obstruction_sensor().calibrated(at=40)
    dc.steps(10, 1, 100).steps(back, -1, 100).wait(6000)
    dc.steps(back, -1, 100).wait(12000).pin(True)
    m = dc.mark()
    dc.open().wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("back", [1, 2])
def test_encoder_door_just_turned_up_is_not_sent_down_by_an_open(
    dc: Door, back: int
) -> None:
    """The opener turned the closing door for the beam, and it is stopped a step or two later."""
    dc.durations(12, 12).obstruction_sensor().calibrated(at=60)
    dc.steps(10, -1, 100).pin(True).steps(back, 1, 100).stop().wait(6000)
    m = dc.mark()
    dc.open().wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("steps", [2, 3])
def test_encoder_door_stopped_soon_after_it_started_down_opens(
    dc: Door, steps: int
) -> None:
    """A coarse encoder, about 15 steps for the whole travel: too few steps to tell from settling, but
    ratgdo stopped the door."""
    dc.durations(12, 12).obstruction_sensor().load(0, 15, 6, True, True).steps(
        4, 1, 800
    )
    dc.wait(12000).close().steps(steps, -1, 800).stop().wait(12000).pin(True)
    m = dc.mark()
    dc.open()
    assert dc.actions(m) == ["OPEN"], dc.trace(m)


@pytest.mark.parametrize("command", [Door.stop, Door.toggle])
def test_encoder_door_that_has_just_started_down_is_stopped(
    dc: Door, command: Command
) -> None:
    """Two steps: it does not read CLOSING yet."""
    dc.durations(12, 12).obstruction_sensor().calibrated(at=60)
    dc.close().steps(2, -1, 150).pin(True)
    assert dc.state != "CLOSING", dc.trace()
    m = dc.mark()
    command(dc).wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)


def test_encoder_toggle_after_the_first_step_down_is_sent(dc: Door) -> None:
    """A coarse encoder takes most of a second to the second step."""
    dc.durations(12, 12).obstruction_sensor().load(0, 15, 9, True, True)
    dc.close().wait(700).steps(1, -1, 0).pin(True)
    m = dc.mark()
    dc.toggle()
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


@pytest.mark.parametrize(
    ("command", "action"),
    [(Door.toggle, "TOGGLE"), (Door.open, "OPEN")],
    ids=["toggle", "open"],
)
def test_encoder_first_step_of_a_late_close_is_a_closing_door(
    dc: Door, command: Command, action: str
) -> None:
    """The opener waits longer after the press than ratgdo does for the first step."""
    dc.obstruction_sensor().calibrated(at=50)
    dc.close().wait(2300).steps(1, -1, 0).pin(True)
    m = dc.mark()
    command(dc)
    assert dc.actions(m) == [action], dc.trace(m)


def test_encoder_open_that_sent_the_door_down_is_corrected_after_one_step(
    dc: Door,
) -> None:
    """The correction's STOP is due before the second step of a coarse encoder."""
    dc.durations(12, 12).obstruction_sensor().load(0, 16, 8, True, True)
    dc.steps(4, 1, 800).wait(12000)
    m = dc.mark()
    dc.open().wait(700).steps(1, -1, 0).pin(True).wait(700)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    dc.steps(1, -1, 0).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP", "OPEN"], dc.trace(m)


def test_encoder_wobble_at_rest_is_not_a_closing_door(dc: Door) -> None:
    half_open(dc, -1).steps(1, -1, 100)
    m = dc.mark()
    dc.toggle()
    assert dc.actions(m) == [], dc.trace(m)


def test_encoder_open_while_a_new_move_is_not_over_is_not_sent(dc: Door) -> None:
    """It came down, then the wall button moved it up a step: the button would send it down."""
    half_open(dc, -1).steps(1, 1, 100)
    m = dc.mark()
    dc.open().wait(1000)
    assert dc.actions(m) == [], dc.trace(m)


def test_encoder_toggle_refused_after_a_reversal_does_not_bring_the_close_back(
    dc: Door,
) -> None:
    """The opener turned the door for the beam, and it is clear again before the next step."""
    dc.durations(12, 12).obstruction_sensor().calibrated(at=60)
    dc.close().steps(8, -1, 150).pin(True).steps(4, 1, 150)
    assert dc.state == "OPENING", dc.trace()
    m = dc.mark()
    dc.toggle().pin(False).steps(8, 1, 150).wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


def test_encoder_door_of_unknown_direction_is_not_opened(dc: Door) -> None:
    """After a restart mid-travel the encoder has not seen the door move."""
    dc.obstruction_sensor().calibrated(at=50).pin(True)
    m = dc.mark()
    dc.open().wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


@pytest.mark.parametrize("command", [Door.close, Door.toggle, move_down, move_up])
@pytest.mark.parametrize("steps", [2, 10], ids=["starting", "opening"])
def test_encoder_door_that_opens_is_left_to_open(
    dc: Door, command: Command, steps: int
) -> None:
    dc.durations(12, 12).obstruction_sensor().calibrated(at=20)
    dc.steps(steps, 1, 100).pin(True)
    m = dc.mark()
    command(dc).steps(10, 1, 100)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.state == "OPENING", dc.trace(m)


@pytest.mark.parametrize("direction", [1, -1])
def test_encoder_door_is_stopped_by_the_user(dc: Door, direction: int) -> None:
    dc.durations(12, 12).obstruction_sensor().calibrated(at=50)
    dc.steps(10, direction, 100).pin(True)
    m = dc.mark()
    dc.stop()
    assert dc.actions(m) == ["STOP"], dc.trace(m)


@pytest.mark.parametrize(("steps", "gap"), [(7, 200), (2, 800), (3, 800)])
def test_encoder_open_that_first_closed_the_door_still_opens_it(
    dc: Door, steps: int, gap: int
) -> None:
    """The button sent the door down, and the beam is blocked then: the correction stops the door and
    its second Open goes out, also with few steps to go by (a coarse encoder)."""
    dc.durations(12, 12).obstruction_sensor().calibrated(at=40)
    dc.steps(10, 1, 100).wait(6000)
    m = dc.mark()
    dc.open().steps(1, -1, gap).pin(True)
    dc.steps(steps - 1, -1, gap).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP", "OPEN"], dc.trace(m)
