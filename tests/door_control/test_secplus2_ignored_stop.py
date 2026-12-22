"""Security+ 2.0 openers that ignore a STOP while the door closes (#58, #490, #719). Some ignore an
OPEN then as well, and only a TOGGLE turns the door around."""

from __future__ import annotations

import pytest

from .door import (
    CLOSE,
    OPEN,
    STATUS_QUERY_PACKET,
    STOP,
    TOGGLE,
    Door,
    press_packet,
    pressed,
)
from .test_secplus2_mashing import TRAVEL_MS, Opener


class IgnoresStop(Opener):
    """Takes no STOP either way."""

    def press(self, action: int) -> None:
        if action != STOP:
            super().press(action)


class IgnoresStopWhileClosing(Opener):
    """Takes a STOP while it opens; while it closes, a TOGGLE only."""

    def press(self, action: int) -> None:
        if self.state == "CLOSING" and action in (OPEN, STOP):
            return
        super().press(action)


def closing(door: Door, opener: type[Opener]) -> tuple[Opener, int]:
    """The door 2 s into a close from fully open."""
    door.obstruction_sensor().durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)
    model = opener(door, "CLOSING", sensors=True)
    model.run(2000)
    return model, door.mark()


def test_open_after_an_ignored_stop_turns_the_door_around(sp2: Door) -> None:
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.stop()
    opener.run(1000)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert min(opener.positions) > 0, "the door closed before it opened"
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(TOGGLE)], sp2.trace(m)


def test_open_after_an_ignored_stop_is_not_held_by_the_closing_delay(
    sp2_delay: Door,
) -> None:
    """The closing delay warns before a close; the TOGGLE here opens the door."""
    sp2_delay.closing_delay(20)  # longer than the close
    opener, m = closing(sp2_delay, IgnoresStopWhileClosing)
    sp2_delay.stop()
    opener.run(1000)
    sp2_delay.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2_delay.state == "OPEN", sp2_delay.trace(m)
    assert min(opener.positions) > 0, "the door closed before it opened"
    assert pressed(sp2_delay, m) == [press_packet(STOP), press_packet(TOGGLE)], (
        sp2_delay.trace(m)
    )


def test_open_after_an_answered_stop_sends_the_open(sp2: Door) -> None:
    opener, m = closing(sp2, Opener)
    sp2.stop()
    opener.run(100)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(OPEN)], sp2.trace(m)


def test_open_after_a_stop_reported_late_opens_the_door(sp2: Door) -> None:
    """The door did stop, and its report is late: the TOGGLE opens it, as it closed last."""
    opener, m = closing(sp2, Opener)
    opener.status_delay_ms = 4000
    sp2.stop()
    opener.run(1000)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert opener.state == sp2.state == "OPEN", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(TOGGLE)], sp2.trace(m)


def test_open_pressed_once_the_wait_ended_turns_the_door_around(sp2: Door) -> None:
    """Nothing waits any more, and the opener would ignore an OPEN as it did the STOP."""
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.stop()
    opener.run(4000)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert min(opener.positions) > 0, "the door closed before it opened"
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(TOGGLE)], sp2.trace(m)


def test_door_that_reverses_while_the_open_waits_on_a_busy_line_gets_no_toggle(
    sp2: Door,
) -> None:
    """A TOGGLE would stop the door; the OPEN is ignored by one that opens already."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.stop().wait(1000).open().line_busy().wait(3000)
    sp2.sp2_status("OPENING").free_line(1000)
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(OPEN)], sp2.trace(m)


def test_toggle_replaces_the_open_waiting_on_a_busy_line(sp2: Door) -> None:
    """The last press wins: the Toggle goes out, and is not taken as a second one."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.stop().wait(1000).open().line_busy().wait(3000)
    sp2.toggle().free_line(1000)
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(TOGGLE)], sp2.trace(m)


def test_stop_of_a_door_an_open_may_have_turned_sends_no_toggle(sp2: Door) -> None:
    """The OPENING and STOPPED reports are lost: a door stopped while opening closes on a TOGGLE."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.open().wait(300).stop().wait(1000).open().wait(4000)
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
        press_packet(OPEN),
    ], sp2.trace(m)


def test_stop_while_closing_asks_where_the_door_is(sp2: Door) -> None:
    """The Open before it turned the door and its report was lost: the STOP's query finds the door
    stopped, which a TOGGLE would close."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.open().wait(3000).stop().wait(2000)
    assert STATUS_QUERY_PACKET in sp2.transmits(m, codes=False), sp2.trace(m)
    sp2.sp2_status("STOPPED").open().wait(4000)
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
        press_packet(OPEN),
    ], sp2.trace(m)


def test_answered_stop_while_closing_sends_no_query(sp2: Door) -> None:
    """Also when the answer takes 0.5 s longer than the 1.1 s of the openers seen."""
    sp2.obstruction_sensor().sp2_status("CLOSING")
    m = sp2.mark()
    sp2.stop().wait(1600).sp2_status("STOPPED").wait(5000)
    assert STATUS_QUERY_PACKET not in sp2.transmits(m, codes=False), sp2.trace(m)


def test_late_closing_report_does_not_answer_the_stop(sp2: Door) -> None:
    """Stop comes before the opener reports the Close: its CLOSING shows the Close, not the STOP."""
    sp2.obstruction_sensor().sp2_status("OPEN")
    m = sp2.mark()
    sp2.close().wait(300).stop().wait(300).sp2_status("CLOSING").wait(500)
    sp2.open().wait(4000)
    assert pressed(sp2, m) == [
        press_packet(CLOSE),
        press_packet(STOP),
        press_packet(TOGGLE),
    ], sp2.trace(m)


def test_stop_answered_after_a_late_closing_report_sends_the_open_at_once(
    sp2: Door,
) -> None:
    """From STOPPED: the CLOSING is the Close's, and the STOPPED behind it answers the STOP."""
    sp2.obstruction_sensor().sp2_status("STOPPED")
    m = sp2.mark()
    sp2.close().wait(300).stop().wait(300).sp2_status("CLOSING").wait(100)
    sp2.open().wait(400).sp2_status("STOPPED").wait(300)
    assert pressed(sp2, m) == [
        press_packet(CLOSE),
        press_packet(STOP),
        press_packet(OPEN),
    ], sp2.trace(m)


def test_open_ignored_before_the_stop_does_not_keep_the_toggle_back(sp2: Door) -> None:
    """The presses in the #490 log: this opener takes neither the first Open nor the Stop."""
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.open()
    opener.run(2600)
    sp2.stop()
    opener.run(500)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert min(opener.positions) > 0, "the door closed before it opened"
    assert pressed(sp2, m) == [
        press_packet(OPEN),
        press_packet(STOP),
        press_packet(TOGGLE),
    ], sp2.trace(m)


def test_stop_after_the_open_calls_it_off(sp2: Door) -> None:
    """The last press wins: nothing turns the door around once the Open is replaced."""
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.stop()
    opener.run(500)
    sp2.open()
    opener.run(500)
    sp2.stop()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "CLOSED", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP)], sp2.trace(m)


def test_open_after_an_ignored_stop_near_the_floor_opens_from_closed(sp2: Door) -> None:
    """CLOSED comes before the wait for the STOP ends: a plain OPEN, not a TOGGLE as well."""
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    opener.run(6000)
    sp2.stop()
    opener.run(500)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP), press_packet(OPEN)], sp2.trace(m)


@pytest.mark.parametrize("wait_ms", [500, 2500])
def test_close_after_an_ignored_stop_lets_the_door_close(
    sp2: Door, wait_ms: int
) -> None:
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.stop()
    opener.run(wait_ms)
    sp2.close()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "CLOSED", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP)], sp2.trace(m)


def test_position_after_an_ignored_stop_lets_the_door_close(sp2: Door) -> None:
    opener, m = closing(sp2, IgnoresStopWhileClosing)
    sp2.stop()
    opener.run(1000)
    sp2.position(0.8)
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "CLOSED", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(STOP)], sp2.trace(m)


def test_open_after_a_stop_ignored_while_opening_sends_nothing_more(sp2: Door) -> None:
    """The door opens already: another press could stop it."""
    sp2.obstruction_sensor().durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)
    opener = IgnoresStop(sp2, "CLOSED", sensors=True)
    m = sp2.mark()
    sp2.open()
    opener.run(2000)
    sp2.stop()
    opener.run(1000)
    sp2.open()
    opener.run(2 * TRAVEL_MS)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert pressed(sp2, m) == [press_packet(OPEN), press_packet(STOP)], sp2.trace(m)
