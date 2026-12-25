"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, and taken as a press of the opener's single button. It calls off what ratgdo has
queued and, without an encoder, moves the door state as that press would; no press is sent."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import PRESS_MS, PRESS_RELEASE_MS, WALL_BUTTON_DEBOUNCE_MS, Door
from .test_dry_contact import pulse_texts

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


def wall_press(d: Door) -> None:
    read(d, True, 200)
    read(d, False, 200)


# The pending stop runs out (STOP_ANSWER_WAIT_MS) and the door reads STOPPED
STOP_SETTLE_MS = 2500


@pytest.fixture
def wired_dc(dc: Door) -> Door:
    """wired, with an encoder."""
    read(dc, False, 100)
    return dc


@pytest.fixture
def wired_delay(dry_delay: Door) -> Door:
    """wired, with a closing delay."""
    read(dry_delay, False, 100)
    return dry_delay


def assert_press_moves(d: Door, state: str, after: list[str]) -> None:
    """A wall press with the door in state is reported and moves the door state to after; no
    press goes out."""
    assert d.state == state
    m = d.mark()
    wall_press(d)
    d.wait(STOP_SETTLE_MS)
    assert d.reports(m, "button") == [PRESSED, RELEASED]
    assert d.states(m) == after, d.trace(m)
    assert d.pins(m) == [], d.trace(m)


def test_a_wall_press_at_closed_is_only_reported(wired: Door) -> None:
    wired.close_limit(True)
    assert_press_moves(wired, "CLOSED", [])


def test_a_wall_press_at_open_is_only_reported(wired: Door) -> None:
    wired.open_limit(True)
    assert_press_moves(wired, "OPEN", [])


def test_a_wall_press_while_closing_reverses_the_door_on_openers_that_reverse(
    wired: Door,
) -> None:
    wired.stop_reverses_while_closing().open_limit(True).open_limit(False)
    assert_press_moves(wired, "CLOSING", ["OPENING"])


@pytest.mark.parametrize(
    ("limit", "moving", "back"),
    [
        pytest.param(Door.close_limit, "OPENING", "CLOSING", id="opening"),
        pytest.param(Door.open_limit, "CLOSING", "OPENING", id="closing"),
    ],
)
def test_a_wall_press_stops_the_door_and_the_next_one_reverses_it(
    wired: Door, limit: Callable[[Door, bool], Door], moving: str, back: str
) -> None:
    limit(wired, True)
    limit(wired, False)
    assert_press_moves(wired, moving, ["STOPPED"])
    assert_press_moves(wired, "STOPPED", [back])


def test_a_wall_press_while_ratgdos_stop_settles_reverses_the_door(wired: Door) -> None:
    """ratgdo's Stop has gone out and the door is coming to rest: a wall press is a press on a
    stopped door, which reverses its last move."""
    wired.close_limit(True).close_limit(False)
    wired.stop()
    read(wired, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    assert_press_moves(wired, "OPENING", ["STOPPED", "CLOSING"])


def test_a_wall_press_calls_off_a_delayed_close(wired_delay: Door) -> None:
    wired_delay.closing_delay(5).open_limit(True)
    wired_delay.close().wait(1000)
    m = wired_delay.mark()
    wall_press(wired_delay)
    wired_delay.wait(10000)
    assert wired_delay.reports(m, "button") == [PRESSED, RELEASED]
    assert wired_delay.pins(m) == [], wired_delay.trace(m)


def test_a_wall_press_calls_off_a_move_to_position(wired: Door) -> None:
    wired.durations(10, 10).close_limit(True)
    wired.position(0.5)
    read(wired, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    wired.close_limit(False).wait(1000)
    m = wired.mark()
    wall_press(wired)
    wired.wait(15000)
    assert wired.reports(m, "button") == [PRESSED, RELEASED]
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.state == "STOPPED", wired.trace(m)


def test_a_wall_press_that_reverses_a_close_sends_no_correction_with_an_encoder(
    wired_dc: Door,
) -> None:
    """A wall press reverses a door ratgdo closes: the opener goes the way the wall press asks,
    and no Stop or Close goes out against it."""
    wired_dc.calibrated(at=50)
    wired_dc.close()
    read(wired_dc, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    wired_dc.steps(3, -1, 60)
    m = wired_dc.mark()
    wall_press(wired_dc)
    wired_dc.steps(3, +1, 60).soft_stop_steps(50, +1).wait(6000)
    assert wired_dc.reports(m, "button") == [PRESSED, RELEASED]
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)
    assert wired_dc.state == "OPEN", wired_dc.trace(m)


def test_a_wall_press_calls_off_a_move_to_position_with_an_encoder(
    wired_dc: Door,
) -> None:
    """A wall press stops a door ratgdo moves to a position: the move's Stop does not go out
    and start it again."""
    wired_dc.durations(10, 10).calibrated(at=0)
    wired_dc.position(0.5)
    read(wired_dc, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    wired_dc.steps(10, +1)
    m = wired_dc.mark()
    wall_press(wired_dc)
    wired_dc.wait(15000)
    assert wired_dc.reports(m, "button") == [PRESSED, RELEASED]
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)


@pytest.mark.parametrize(
    "command",
    [
        pytest.param(Door.close, id="close"),
        pytest.param(lambda door: door.position(0.5), id="position"),
    ],
)
def test_a_command_at_open_while_the_wall_button_is_held_is_ignored(
    wired: Door, command: Callable[[Door], Door]
) -> None:
    """The wall button holds the line: the opener cannot see ratgdo's press, so none goes out, and
    no move timer starts to send a Stop once the button is released."""
    wired.durations(10, 10).open_limit(True)
    read(wired, True, 200)
    m = wired.mark()
    command(wired)
    read(wired, True, 1000)
    read(wired, False, 200)
    wired.wait(12000)
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.states(m) == [], wired.trace(m)


@pytest.mark.parametrize(
    "command",
    [
        pytest.param(Door.stop, id="stop"),
        pytest.param(Door.close, id="close"),
        pytest.param(lambda door: door.position(0.5), id="position"),
        pytest.param(Door.toggle, id="toggle"),
        pytest.param(Door.open, id="open"),
    ],
)
def test_a_command_while_the_wall_button_is_held_does_not_plan_a_press(
    wired: Door, command: Callable[[Door], Door]
) -> None:
    """The wall button started opening the door. A rejected command must not invent a STOP
    or send a press after the button is released."""
    wired.durations(10, 10).close_limit(True)
    read(wired, True, 200)
    wired.close_limit(False)
    m = wired.mark()
    command(wired)
    read(wired, True, 200)
    read(wired, False, 200)
    wired.wait(STOP_SETTLE_MS)
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.states(m) == [], wired.trace(m)
    assert wired.state == "OPENING"


def test_a_multi_press_open_while_the_wall_button_is_held_is_ignored(
    wired: Door,
) -> None:
    wired.stop_reverses_while_closing().close_limit(True).close_limit(False)
    # A single wall press stopped the opening door. It is still held.
    read(wired, True, STOP_SETTLE_MS + 100)
    assert wired.state == "STOPPED"
    m = wired.mark()
    wired.open()
    read(wired, False, 200)
    wired.wait(8000)
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.states(m) == [], wired.trace(m)


def test_a_delayed_close_while_the_wall_button_is_held_is_ignored(
    wired_delay: Door,
) -> None:
    wired_delay.closing_delay(5).open_limit(True)
    read(wired_delay, True, 200)
    m = wired_delay.mark()
    wired_delay.close()
    read(wired_delay, False, 200)
    wired_delay.wait(10000)
    assert wired_delay.pins(m) == [], wired_delay.trace(m)
    assert wired_delay.states(m) == [], wired_delay.trace(m)


def test_a_close_that_waits_for_the_stop_is_ignored_while_the_wall_button_is_held(
    dc_delay: Door,
) -> None:
    """The wall button goes down as the door coasts to its stop: the closing delay does not hold
    the Close back until the button is released."""
    read(dc_delay, False, 100)
    dc_delay.closing_delay(5).calibrated(at=20)
    dc_delay.open().steps(6, +1, 300)
    dc_delay.close()
    read(dc_delay, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    m = dc_delay.mark()
    read(dc_delay, True, 3000)
    assert dc_delay.state == "STOPPED", dc_delay.trace(m)
    read(dc_delay, False, 200)
    dc_delay.wait(10_000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_a_rejected_close_cannot_correct_a_wall_button_move_with_an_encoder(
    wired_dc: Door,
) -> None:
    wired_dc.calibrated(at=50)
    read(wired_dc, True, 200)
    m = wired_dc.mark()
    wired_dc.close()
    read(wired_dc, False, 200)
    wired_dc.steps(10, +1, 150).wait(6000)
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)


def test_a_position_stop_due_while_the_wall_button_is_held_is_ignored(
    wired: Door,
) -> None:
    """A button held through ratgdo's position press has not made a press of its own.
    Even so, while it holds the line the move's STOP cannot go out."""
    wired.durations(10, 10).close_limit(True)
    wired.position(0.5)
    read(wired, True, 200)
    wired.close_limit(False)
    read(wired, True, PRESS_MS + PRESS_RELEASE_MS)
    m = wired.mark()
    read(wired, True, 5000)
    read(wired, False, 200)
    wired.wait(STOP_SETTLE_MS)
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.states(m) == [], wired.trace(m)
    assert wired.state == "OPENING"


def test_a_correction_refused_while_the_wall_button_is_held_stays_refused(
    wired_dc: Door,
) -> None:
    """The wall button held through ratgdo's Close made no press of its own, so the Close's
    wrong-direction correction is still armed. Its STOP falls due while the button holds the line:
    no press goes out, nor once the button is released with the door still on its way up."""
    wired_dc.calibrated(at=30)
    wired_dc.close()
    read(wired_dc, True, PRESS_MS + PRESS_RELEASE_MS + 100)
    m = wired_dc.mark()
    wired_dc.steps(10, +1, 150)
    read(wired_dc, False, 100)
    wired_dc.steps(20, +1, 150).wait(6000)
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)


def test_a_stop_while_the_wall_button_is_held_calls_off_a_close_behind_a_sent_stop(
    wired: Door,
) -> None:
    """ratgdo's Close sent a STOP and waits behind it; the wall button is held through that
    press. A Stop while it is held sends nothing, but calls off the Close: no pulse goes out once
    the button is released."""
    wired.durations(10, 10).close_limit(True).close_limit(False).wait(2000)
    m = wired.mark()
    wired.close()
    read(wired, True, 100)
    read(wired, True, PRESS_MS + PRESS_RELEASE_MS)
    wired.stop()
    read(wired, True, 200)
    read(wired, False, 200)
    wired.wait(8000)
    assert pulse_texts(wired, m) == ["tx 1", "tx 0"], wired.trace(m)
    assert wired.states(m) == ["STOPPED"], wired.trace(m)


def test_a_stop_while_the_wall_button_is_held_makes_no_stop_of_its_own(
    wired: Door,
) -> None:
    """The wall button held through ratgdo's Open made no press: the door still opens. A Stop
    while it is held sends nothing and shows no STOPPED."""
    wired.durations(10, 10).close_limit(True)
    wired.open()
    read(wired, True, 100)
    wired.close_limit(False)
    read(wired, True, PRESS_MS + PRESS_RELEASE_MS)
    m = wired.mark()
    wired.stop()
    read(wired, True, 200)
    read(wired, False, 200)
    wired.wait(STOP_SETTLE_MS)
    assert wired.pins(m) == [], wired.trace(m)
    assert wired.states(m) == [], wired.trace(m)
    assert wired.state == "OPENING", wired.trace(m)


def test_a_new_stop_after_the_held_wall_button_releases_goes_out(wired: Door) -> None:
    wired.close_limit(True)
    read(wired, True, 200)
    wired.close_limit(False)
    wired.stop()  # rejected while the button is held
    read(wired, False, 200)
    m = wired.mark()
    wired.stop()
    wired.wait(STOP_SETTLE_MS)
    assert wired.states(m) == ["STOPPED"], wired.trace(m)
    assert pulse_texts(wired, m) == ["tx 1", "tx 0"], wired.trace(m)


def test_a_blocked_position_stop_leaves_the_encoder_end_authoritative(
    wired_dc: Door,
) -> None:
    """The button holds through ratgdo's own press, so the planned position STOP is rejected.
    Without a STOP that goes out, the actual endpoint can still be learned."""
    wired_dc.durations(10, 10).calibrated(at=0)
    wired_dc.position(0.5)
    read(wired_dc, True, PRESS_MS + PRESS_RELEASE_MS + 200)
    m = wired_dc.mark()
    wired_dc.soft_stop_steps(100, +1).wait(12000)
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)
    assert wired_dc.state == "OPEN", wired_dc.trace(m)


def test_a_wall_press_held_through_ratgdos_press_changes_no_door_state(
    wired: Door,
) -> None:
    """The opener sees one press: ratgdo's, which holds the line the wall button keeps shorted. The
    wall button is reported, and the door state follows ratgdo's press alone."""
    wired.close_limit(True)
    m = wired.mark()
    wired.open()
    read(wired, True, 200)
    wired.close_limit(False)
    read(wired, True, PRESS_MS + PRESS_RELEASE_MS)
    read(wired, False, 200)
    wired.wait(STOP_SETTLE_MS)
    assert wired.reports(m, "button") == [PRESSED, RELEASED]
    assert wired.states(m) == ["OPENING"], wired.trace(m)
    assert pulse_texts(wired, m) == ["tx 1", "tx 0"], wired.trace(m)


def test_a_wall_press_after_ratgdos_press_released_changes_the_door_state(
    wired: Door,
) -> None:
    wired.close_limit(True)
    wired.open()
    read(wired, True, PRESS_MS)
    read(wired, False, PRESS_RELEASE_MS + 200)
    wired.close_limit(False)
    assert_press_moves(wired, "OPENING", ["STOPPED"])


def test_a_wall_press_then_a_move_by_the_opener_sends_nothing_with_an_encoder(
    wired_dc: Door,
) -> None:
    wired_dc.calibrated(at=0)
    assert_press_moves(wired_dc, "CLOSED", [])
    m = wired_dc.mark()
    wired_dc.soft_stop_steps(100, +1).wait(12000)
    assert wired_dc.states(m) == ["OPENING", "OPEN"], wired_dc.trace(m)
    assert wired_dc.actions(m) == []
    assert wired_dc.pins(m) == []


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


def test_a_close_refused_at_rest_does_not_close_a_later_open_with_an_encoder(
    wired_dc: Door,
) -> None:
    """ratgdo's Close stops the opening door first, and the wall button is held through that press
    until the door rests: the Close is refused. A remote opens the door later, and ratgdo must not
    turn it round for that Close."""
    wired_dc.calibrated(at=50)
    wired_dc.steps(10, +1, 150)
    assert wired_dc.state == "OPENING"
    m = wired_dc.mark()
    wired_dc.close()
    read(wired_dc, True, 6000)
    assert wired_dc.state == "STOPPED", wired_dc.trace(m)
    read(wired_dc, False, 200)
    m = wired_dc.mark()
    wired_dc.steps(10, +1, 150).wait(6000)
    assert wired_dc.actions(m) == [], wired_dc.trace(m)
    assert wired_dc.pins(m) == [], wired_dc.trace(m)


@pytest.mark.parametrize(
    "direction",
    [pytest.param(-1, id="turned"), pytest.param(+1, id="same-way")],
)
def test_a_stop_after_a_wall_press_restarts_a_stopping_door_with_an_encoder(
    wired_dc: Door, direction: int
) -> None:
    """ratgdo's Stop has gone out and a wall press starts the door again before it is seen at rest: a
    second Stop is sent, not taken for the one on its way."""
    wired_dc.calibrated(at=30)
    wired_dc.steps(10, +1, 150)
    wired_dc.stop()
    read(wired_dc, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    wall_press(wired_dc)
    wired_dc.steps(6, direction, 150)
    m = wired_dc.mark()
    wired_dc.stop()
    wired_dc.steps(4, direction, 150)
    assert wired_dc.actions(m) == ["STOP"], wired_dc.trace(m)


def test_a_stop_right_after_a_wall_press_at_an_end_is_sent(wired: Door) -> None:
    """The press starts the door, though its limit switch still shows OPEN."""
    wired.obstruction_sensor().open_limit(True).wait(5000)
    wall_press(wired)
    m = wired.mark()
    wired.stop().wait(1000)
    assert wired.actions(m) == ["STOP"], wired.trace(m)


def test_a_close_right_after_a_wall_press_at_open_sends_nothing(wired: Door) -> None:
    """The door closes already: another press would stop it."""
    wired.obstruction_sensor().open_limit(True).wait(5000)
    wall_press(wired)
    m = wired.mark()
    wired.close().wait(1000)
    assert wired.actions(m) == [], wired.trace(m)


def test_a_close_two_seconds_after_a_wall_press_the_opener_missed_is_sent(
    wired: Door,
) -> None:
    wired.obstruction_sensor().open_limit(True).wait(5000)
    wall_press(wired)
    m = wired.mark()
    wired.wait(2000).close().wait(1000)
    assert wired.actions(m) == ["CLOSE"], wired.trace(m)
