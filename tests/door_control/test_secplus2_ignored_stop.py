"""Security+ 2.0 openers that ignore a STOP while the door closes (#58, #490, #719). Some ignore an
OPEN then as well, and only a TOGGLE turns the door around."""

from __future__ import annotations

import pytest

from .door import OPEN, STOP, TOGGLE, Door, press_packet, pressed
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
