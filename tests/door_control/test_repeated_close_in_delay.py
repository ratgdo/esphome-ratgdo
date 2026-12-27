"""A second Close while the closing delay holds the first one back.

Its countdown goes on: started over, it would keep the door open for longer with every press of someone who sees
nothing happen.
"""

from __future__ import annotations

from collections.abc import Callable

from .door import Door, set_up

DELAY_S = 5


def _hold_back(door: Door, command: Callable[[Door], Door] = Door.close) -> int:
    """Send a command that waits for the delay and let 3 s of it pass."""
    mark = door.mark()
    command(door).wait(3000)
    set_up(door, door.timer_pending("door_action"))
    return mark


def test_secplus2_repeated_close_keeps_the_countdown(sp2_delay: Door) -> None:
    sp2_delay.obstruction_sensor().received("OPEN").closing_delay(DELAY_S)
    m = _hold_back(sp2_delay)
    sp2_delay.close().wait(1900)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)
    sp2_delay.wait(200)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)
    sp2_delay.wait(5000)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_secplus1_repeated_close_keeps_the_countdown(sp1_delay: Door) -> None:
    sp1_delay.obstruction_sensor().opener("STOPPED").closing_delay(DELAY_S)
    m = sp1_delay.mark()
    sp1_delay.close().run(3000).close().run(1500)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)
    sp1_delay.run(1000)
    assert sp1_delay.presses(m) == 1, sp1_delay.trace(m)


def test_dry_contact_repeated_close_keeps_the_countdown(dry_delay: Door) -> None:
    dry_delay.obstruction_sensor().closing_delay(DELAY_S).open_limit(True).wait(3000)
    m = _hold_back(dry_delay)
    dry_delay.close().wait(1900)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)
    dry_delay.wait(200)
    assert len(dry_delay.actions(m)) == 1, dry_delay.trace(m)


def test_the_log_says_that_a_close_waits(sp2_delay: Door) -> None:
    sp2_delay.obstruction_sensor().received("OPEN").closing_delay(DELAY_S)
    m = _hold_back(sp2_delay)
    sp2_delay.close()
    assert sp2_delay.log_texts("Sending CLOSE in 5s", m) == ["D Sending CLOSE in 5s"]
    assert sp2_delay.log_texts("Close already waits", m) == ["D Close already waits"]


def test_close_after_a_stop_waits_out_a_whole_delay(sp2_delay: Door) -> None:
    sp2_delay.obstruction_sensor().received("OPEN").closing_delay(DELAY_S)
    m = _hold_back(sp2_delay)
    sp2_delay.stop().close().wait(4900)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)
    sp2_delay.wait(200)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_close_after_the_delay_was_shortened_waits_the_new_one(sp2_delay: Door) -> None:
    sp2_delay.obstruction_sensor().received("OPEN").closing_delay(30)
    m = _hold_back(sp2_delay)
    sp2_delay.closing_delay(2).close().wait(2100)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_close_after_the_delay_was_turned_off_replaces_a_held_back_toggle(
    sp2_delay: Door,
) -> None:
    sp2_delay.obstruction_sensor().received("OPEN").closing_delay(30)
    m = _hold_back(sp2_delay, Door.toggle)
    sp2_delay.closing_delay(0).close().wait(200)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_close_replaces_a_held_back_move_down(sp2_delay: Door) -> None:
    """All the way: no STOP on the way down."""
    sp2_delay.obstruction_sensor().received("OPEN").durations(10, 10)
    sp2_delay.closing_delay(DELAY_S)
    m = _hold_back(sp2_delay, lambda door: door.position(0.5))
    sp2_delay.close().wait(5100).received("CLOSING").wait(9000)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_dry_contact_repeated_close_is_corrected_when_it_opens_the_door(
    dc_delay: Door,
) -> None:
    """A remote closes the door partway and stops it in the delay, so the one button then opens it."""
    dc_delay.calibrated(at=100).obstruction_sensor().closing_delay(30).wait(1000)
    due = dc_delay.now + 30_000
    m = _hold_back(dc_delay)
    dc_delay.soft_stop_steps(30, -1).wait(8000)
    set_up(
        dc_delay, dc_delay.state == "STOPPED" and dc_delay.timer_pending("door_action")
    )
    dc_delay.close().wait(due - dc_delay.now)
    set_up(dc_delay, dc_delay.actions(m) == ["CLOSE"])
    dc_delay.wait(900).steps(6, 1).wait(1000)
    assert dc_delay.actions(m) == ["CLOSE", "STOP"], dc_delay.trace(m)


def test_repeated_close_at_closed_waits_out_a_whole_delay(sp2_delay: Door) -> None:
    """Such as a nightly Close: there is no open door that would stay open for longer."""
    sp2_delay.obstruction_sensor().received("CLOSED").closing_delay(DELAY_S)
    m = _hold_back(sp2_delay)
    sp2_delay.close().wait(4900)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)
    sp2_delay.wait(200)
    assert sp2_delay.actions(m) == ["CLOSE"], sp2_delay.trace(m)


def test_dry_contact_repeated_close_stops_a_door_that_starts_to_move(
    dc_delay: Door,
) -> None:
    """It still reads OPEN: the Close goes behind a STOP, as for any moving door."""
    dc_delay.calibrated(at=100).obstruction_sensor().closing_delay(DELAY_S).wait(1000)
    m = _hold_back(dc_delay)
    dc_delay.steps(3, -1, 150)
    set_up(dc_delay, dc_delay.state == "OPEN")
    dc_delay.close()
    assert dc_delay.actions(m) == ["STOP"], dc_delay.trace(m)
