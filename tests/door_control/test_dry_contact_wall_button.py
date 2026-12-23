"""The wall button of a dry contact opener, read from the control line it shares with ratgdo's own
presses: reported, and taken as a press of the opener's single button. It calls off what ratgdo has
queued and, without an encoder, moves the door state as that press would; no press is sent."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import PRESS_MS, PRESS_RELEASE_MS, WALL_BUTTON_DEBOUNCE_MS, Door

# The pending stop runs out (STOP_ANSWER_WAIT_MS) and the door reads STOPPED
STOP_SETTLE_MS = 2500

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


def wall_press(d: Door) -> None:
    read(d, True, 200)
    read(d, False, 200)


def assert_only_reported(d: Door, state: str) -> None:
    """A wall press with the door in state is reported, and does nothing else."""
    assert d.state == state
    m = d.mark()
    wall_press(d)
    assert reports(d, m) == [PRESSED, RELEASED]
    assert d.state == state
    assert d.states(m) == []
    assert d.pins(m) == []


def assert_press_moves(d: Door, state: str, after: list[str]) -> None:
    """A wall press with the door in state is reported and moves the door state to after; no
    press goes out."""
    assert d.state == state
    m = d.mark()
    wall_press(d)
    d.wait(STOP_SETTLE_MS)
    assert reports(d, m) == [PRESSED, RELEASED]
    assert d.states(m) == after, d.trace(m)
    assert d.pins(m) == [], d.trace(m)


def test_a_wall_press_at_closed_is_only_reported(dry: Door) -> None:
    dry.close_limit(True)
    assert_only_reported(dry, "CLOSED")


def test_a_wall_press_while_opening_stops_the_door(dry: Door) -> None:
    dry.close_limit(True).close_limit(False)
    assert_press_moves(dry, "OPENING", ["STOPPED"])


def test_a_wall_press_at_open_is_only_reported(dry: Door) -> None:
    dry.open_limit(True)
    assert_only_reported(dry, "OPEN")


def test_a_wall_press_while_closing_stops_the_door(dry: Door) -> None:
    dry.open_limit(True).open_limit(False)
    assert_press_moves(dry, "CLOSING", ["STOPPED"])


def test_a_wall_press_while_closing_reverses_the_door_on_openers_that_reverse(
    dry: Door,
) -> None:
    dry.stop_reverses_while_closing().open_limit(True).open_limit(False)
    assert_press_moves(dry, "CLOSING", ["OPENING"])


def test_a_wall_press_at_a_stop_from_closing_opens_the_door(dry: Door) -> None:
    dry.open_limit(True).open_limit(False)
    assert_press_moves(dry, "CLOSING", ["STOPPED"])
    assert_press_moves(dry, "STOPPED", ["OPENING"])


def test_a_wall_press_at_a_stop_from_opening_closes_the_door(dry: Door) -> None:
    dry.close_limit(True).close_limit(False)
    assert_press_moves(dry, "OPENING", ["STOPPED"])
    assert_press_moves(dry, "STOPPED", ["CLOSING"])


def test_a_wall_press_while_ratgdos_stop_settles_reverses_the_door(dry: Door) -> None:
    """ratgdo's Stop has gone out and the door is coming to rest: a wall press is a press on a
    stopped door, which reverses its last move."""
    dry.close_limit(True).close_limit(False)
    dry.stop()
    read(dry, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    assert dry.state == "OPENING"
    m = dry.mark()
    wall_press(dry)
    dry.wait(STOP_SETTLE_MS)
    assert reports(dry, m) == [PRESSED, RELEASED]
    assert dry.states(m) == ["STOPPED", "CLOSING"], dry.trace(m)
    assert dry.pins(m) == [], dry.trace(m)


def test_a_wall_press_calls_off_a_delayed_close(dry_delay: Door) -> None:
    dry_delay.closing_delay(5).open_limit(True)
    dry_delay.close().wait(1000)
    m = dry_delay.mark()
    wall_press(dry_delay)
    dry_delay.wait(10000)
    assert reports(dry_delay, m) == [PRESSED, RELEASED]
    assert dry_delay.pins(m) == [], dry_delay.trace(m)


def test_a_wall_press_calls_off_a_move_to_position(dry: Door) -> None:
    dry.durations(10, 10).close_limit(True)
    dry.position(0.5)
    read(dry, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    dry.close_limit(False).wait(1000)
    m = dry.mark()
    wall_press(dry)
    dry.wait(15000)
    assert reports(dry, m) == [PRESSED, RELEASED]
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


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


def test_a_wall_press_that_reverses_a_close_sends_no_correction_with_an_encoder(
    dc: Door,
) -> None:
    """A wall press reverses a door ratgdo closes: the opener goes the way the wall press asks,
    and no Stop or Close goes out against it."""
    dc.calibrated(at=50)
    dc.close()
    read(dc, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    dc.steps(3, -1, 60)
    m = dc.mark()
    wall_press(dc)
    dc.steps(3, +1, 60).soft_stop_steps(50, +1).wait(6000)
    assert reports(dc, m) == [PRESSED, RELEASED]
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.pins(m) == [], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_a_wall_press_calls_off_a_move_to_position_with_an_encoder(dc: Door) -> None:
    """A wall press stops a door ratgdo moves to a position: the move's Stop does not go out
    and start it again."""
    dc.durations(10, 10).calibrated(at=0)
    dc.position(0.5)
    read(dc, False, PRESS_MS + PRESS_RELEASE_MS + LOOP_MS)
    dc.steps(10, +1)
    m = dc.mark()
    wall_press(dc)
    dc.wait(15000)
    assert reports(dc, m) == [PRESSED, RELEASED]
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.pins(m) == [], dc.trace(m)


def test_a_close_while_the_wall_button_is_held_is_ignored(dry: Door) -> None:
    """The wall button holds the line: the opener cannot see ratgdo's press, so none goes out."""
    dry.open_limit(True)
    read(dry, True, 200)
    m = dry.mark()
    dry.close()
    read(dry, True, 1000)
    read(dry, False, 200)
    dry.wait(12000)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)


def test_a_move_to_position_while_the_wall_button_is_held_is_ignored(dry: Door) -> None:
    """No press goes out, and no move timer starts to send a Stop once the wall button is
    released."""
    dry.durations(10, 10).open_limit(True)
    read(dry, True, 200)
    m = dry.mark()
    dry.position(0.5)
    read(dry, True, 1000)
    read(dry, False, 200)
    dry.wait(12000)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)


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
    dry: Door, command: Callable[[Door], Door]
) -> None:
    """The wall button started opening the door. A rejected command must not invent a STOP
    or send a press after the button is released."""
    dry.durations(10, 10).close_limit(True)
    read(dry, True, 200)
    dry.close_limit(False)
    m = dry.mark()
    command(dry)
    read(dry, True, 200)
    read(dry, False, 200)
    dry.wait(STOP_SETTLE_MS)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)
    assert dry.state == "OPENING"


def test_a_multi_press_open_while_the_wall_button_is_held_is_ignored(
    dry: Door,
) -> None:
    dry.stop_reverses_while_closing().close_limit(True).close_limit(False)
    # A single wall press stopped the opening door. It is still held.
    read(dry, True, STOP_SETTLE_MS + 100)
    assert dry.state == "STOPPED"
    m = dry.mark()
    dry.open()
    read(dry, False, 200)
    dry.wait(8000)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)


def test_a_delayed_close_while_the_wall_button_is_held_is_ignored(
    dry_delay: Door,
) -> None:
    dry_delay.closing_delay(5).open_limit(True)
    read(dry_delay, True, 200)
    m = dry_delay.mark()
    dry_delay.close()
    read(dry_delay, False, 200)
    dry_delay.wait(10000)
    assert dry_delay.pins(m) == [], dry_delay.trace(m)
    assert dry_delay.states(m) == [], dry_delay.trace(m)


def test_a_rejected_close_cannot_correct_a_wall_button_move_with_an_encoder(
    dc: Door,
) -> None:
    dc.calibrated(at=50)
    read(dc, True, 200)
    m = dc.mark()
    dc.close()
    read(dc, False, 200)
    dc.steps(10, +1, 150).wait(6000)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.pins(m) == [], dc.trace(m)


def test_a_position_stop_due_while_the_wall_button_is_held_is_ignored(
    dry: Door,
) -> None:
    """A button held through ratgdo's position press has not made a press of its own.
    Even so, while it holds the line the move's STOP cannot go out."""
    dry.durations(10, 10).close_limit(True)
    dry.position(0.5)
    read(dry, True, 200)
    dry.close_limit(False)
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    m = dry.mark()
    read(dry, True, 5000)
    read(dry, False, 200)
    dry.wait(STOP_SETTLE_MS)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)
    assert dry.state == "OPENING"


def test_a_correction_due_while_the_wall_button_is_held_is_ignored(dc: Door) -> None:
    """The wall button held through ratgdo's Close made no press of its own, so the Close's
    wrong-direction correction is still armed. Its STOP falls due while the button holds the line:
    no press goes out."""
    dc.calibrated(at=50)
    dc.close()
    read(dc, True, PRESS_MS + PRESS_RELEASE_MS + 100)
    m = dc.mark()
    dc.steps(5, +1, 150)
    read(dc, True, 1000)
    read(dc, False, 200)
    dc.wait(1000)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.pins(m) == [], dc.trace(m)


def test_a_stop_while_the_wall_button_is_held_calls_off_a_close_behind_a_sent_stop(
    dry: Door,
) -> None:
    """ratgdo's Close sent a STOP and waits behind it; the wall button is held through that
    press. A Stop while it is held sends nothing, but calls off the Close: no pulse goes out once
    the button is released."""
    dry.durations(10, 10).close_limit(True).close_limit(False).wait(2000)
    m = dry.mark()
    dry.close()
    read(dry, True, 100)
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    dry.stop()
    read(dry, True, 200)
    read(dry, False, 200)
    dry.wait(8000)
    assert [e.text for e in dry.pins(m)] == ["tx 1", "tx 0"], dry.trace(m)
    assert dry.states(m) == ["STOPPED"], dry.trace(m)


def test_a_stop_while_the_wall_button_is_held_makes_no_stop_of_its_own(
    dry: Door,
) -> None:
    """The wall button held through ratgdo's Open made no press: the door still opens. A Stop
    while it is held sends nothing and shows no STOPPED."""
    dry.durations(10, 10).close_limit(True)
    dry.open()
    read(dry, True, 100)
    dry.close_limit(False)
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    m = dry.mark()
    dry.stop()
    read(dry, True, 200)
    read(dry, False, 200)
    dry.wait(STOP_SETTLE_MS)
    assert dry.pins(m) == [], dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_a_new_stop_after_the_held_wall_button_releases_goes_out(dry: Door) -> None:
    dry.close_limit(True)
    read(dry, True, 200)
    dry.close_limit(False)
    dry.stop()  # rejected while the button is held
    read(dry, False, 200)
    m = dry.mark()
    dry.stop()
    dry.wait(STOP_SETTLE_MS)
    assert dry.states(m) == ["STOPPED"], dry.trace(m)
    assert [e.text for e in dry.pins(m)] == ["tx 1", "tx 0"], dry.trace(m)


def test_a_blocked_position_stop_leaves_the_encoder_end_authoritative(dc: Door) -> None:
    """The button holds through ratgdo's own press, so the planned position STOP is rejected.
    Without a STOP that goes out, the actual endpoint can still be learned."""
    dc.durations(10, 10).calibrated(at=0)
    dc.position(0.5)
    read(dc, True, PRESS_MS + PRESS_RELEASE_MS + 200)
    m = dc.mark()
    dc.soft_stop_steps(100, +1).wait(12000)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.pins(m) == [], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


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


def test_a_wall_press_held_through_ratgdos_press_changes_no_door_state(
    dry: Door,
) -> None:
    """The opener sees one press: ratgdo's, which holds the line the wall button keeps shorted. The
    wall button is reported, and the door state follows ratgdo's press alone."""
    dry.close_limit(True)
    m = dry.mark()
    dry.open()
    read(dry, True, 200)
    dry.close_limit(False)
    read(dry, True, PRESS_MS + PRESS_RELEASE_MS)
    read(dry, False, 200)
    dry.wait(STOP_SETTLE_MS)
    assert reports(dry, m) == [PRESSED, RELEASED]
    assert dry.states(m) == ["OPENING"], dry.trace(m)
    assert [e.text for e in dry.pins(m)] == ["tx 1", "tx 0"], dry.trace(m)


def test_a_wall_press_after_ratgdos_press_released_changes_the_door_state(
    dry: Door,
) -> None:
    dry.close_limit(True)
    dry.open()
    read(dry, True, PRESS_MS)
    read(dry, False, PRESS_RELEASE_MS + 200)
    dry.close_limit(False)
    assert_press_moves(dry, "OPENING", ["STOPPED"])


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
