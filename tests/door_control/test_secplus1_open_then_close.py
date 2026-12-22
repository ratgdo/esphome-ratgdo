"""Security+ 1.0: a Close pressed right after an Open from STOPPED. The door has one toggle button,
so that Open takes up to three toggles: the first closes the door, and the later ones follow the
states the opener reports. The Close is the last press, so the door must end closed.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import pytest

from .door import Door, known_bug
from .test_secplus1_emulated_close import BUS_STEP, FULL, FakeOpener

DOOR_PRESS = "30"
DOOR_RELEASE = "31"
POLL_MS = 250
TRAVEL_MS = 13500  # a full move, soft stop included


@pytest.fixture(
    autouse=True,
    params=[lambda door: door, Door.obstruction_sensor],
    ids=["no-sensor", "sensor"],
)
def _sensor(request: pytest.FixtureRequest) -> None:
    """A Close must not depend on whether an obstruction sensor was detected."""
    door = next(name for name in request.fixturenames if name.startswith("sp1"))
    request.param(request.getfixturevalue(door))


class ToggleOpener(FakeOpener):
    """Stopped half way, and confirmed so, with a wall panel that polls the door every POLL_MS."""

    def __init__(self, door: Door, last_direction: int = 1) -> None:
        """last_direction: the way it moved before it stopped, +1 up or -1 down."""
        super().__init__(door)
        self.position = FULL // 2
        self.last_direction = last_direction
        self.ms = 0
        door.opener("STOPPED")
        self.mark = door.mark()

    @property
    def presses(self) -> int:
        """Door presses that reached the opener."""
        return self.sp1.sent(self.mark).count(DOOR_PRESS)

    def run(self, ms: int, *, busy: bool = False) -> ToggleOpener:
        for _ in range(ms // BUS_STEP):
            self.ms += BUS_STEP
            polled = self.ms % POLL_MS == 0
            # The poll's bytes keep the bus busy up to the report
            self.bus(BUS_STEP, busy=busy or polled)
            if polled:
                self._answer("38", self.sp1.now)
        return self

    def expect(self, state: str, shown: str, presses: int) -> None:
        """The moment a test sets up. Not an assert: a known_bug test must not pass for a failed
        setup."""
        now = (self.state, self.sp1.state, self.presses)
        if now != (state, shown, presses):
            raise RuntimeError(f"setup reached {now}\n{self.sp1.trace(self.mark)}")


class HeldPressOpener(ToggleOpener):
    """Takes a second press before the first one's release as the same press, still held (#824).
    Which of the two a real opener does is not known."""

    held = False

    def _answer(self, byte: str, now: int) -> None:
        pressed = byte == DOOR_PRESS
        if not (pressed and self.held):
            super()._answer(byte, now)
        self.held = pressed or (self.held and byte != DOOR_RELEASE)


class ReversingOpener(ToggleOpener):
    """A toggle while closing opens the door instead of stopping it, as some openers do."""

    def _toggle(self, now: int) -> None:
        closing = self.state == "CLOSING"
        super()._toggle(now)
        if closing:
            super()._toggle(now)


# Under either reading of a second press, one press must do
either_opener = pytest.mark.parametrize("model", [ToggleOpener, HeldPressOpener])


def test_open_from_stopped_opens_the_door(sp1: Door) -> None:
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


@known_bug("#824: the second toggle goes out before the first one's release")
def test_open_from_stopped_opens_the_door_when_presses_can_be_held(sp1: Door) -> None:
    opener = HeldPressOpener(sp1)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)


@either_opener
def test_close_from_stopped_closes_the_door(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    opener = model(sp1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@either_opener
def test_close_before_the_first_closing_report(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    """The Open's toggle went out, and no report has shown yet what it did."""
    opener = model(sp1)
    sp1.open()
    opener.run(100)
    opener.expect("CLOSING", "STOPPED", presses=1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_close_before_the_first_report_of_a_toggle_that_opened_the_door(
    sp1: Door,
) -> None:
    """Stopped on its way down, the door opens on the Open's first toggle: the Close stops it and
    then closes it."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.open()
    opener.run(100)
    opener.expect("OPENING", "STOPPED", presses=1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


@either_opener
def test_close_between_the_first_closing_report_and_its_confirmation(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    """The first CLOSING queued the Open's second toggle, not sent yet, and the door still reads
    STOPPED."""
    opener = model(sp1)
    sp1.open()
    opener.run(POLL_MS)
    opener.expect("CLOSING", "STOPPED", presses=1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@either_opener
def test_close_before_the_opens_toggle_went_out(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    opener = model(sp1)
    sp1.open()
    opener.run(100, busy=True)
    opener.expect("STOPPED", "STOPPED", presses=0)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@either_opener
def test_close_at_closing_calls_off_the_opens_waiting_toggle(
    sp1: Door, model: type[ToggleOpener]
) -> None:
    """A busy bus holds the Open's second toggle until CLOSING is confirmed."""
    opener = model(sp1)
    sp1.open()
    opener.run(100).run(2 * POLL_MS, busy=True)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_stop_between_the_first_closing_report_and_its_confirmation(sp1: Door) -> None:
    """The Open's second toggle is the one that stops the door: the Stop leaves it queued."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(POLL_MS)
    opener.expect("CLOSING", "STOPPED", presses=1)
    sp1.stop()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("STOPPED", "STOPPED"), sp1.trace(opener.mark)
    assert opener.last_direction == -1, sp1.trace(opener.mark)
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_close_after_the_opens_second_toggle_before_its_report(sp1: Door) -> None:
    """The second toggle stopped the door on its way down, so the next one opens it."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(POLL_MS + 100)
    opener.expect("STOPPED", "STOPPED", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


def test_close_at_closing_after_the_opens_second_toggle(sp1: Door) -> None:
    """A busy bus held the second toggle until CLOSING was confirmed; it is out, unreported."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100)
    opener.expect("STOPPED", "CLOSING", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


def test_close_before_the_opens_toggle_went_out_for_a_door_stopped_closing(
    sp1: Door,
) -> None:
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.open()
    opener.run(100, busy=True)
    opener.expect("STOPPED", "STOPPED", presses=0)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


def test_close_alone_closes_a_door_stopped_closing(sp1: Door) -> None:
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


def test_close_whose_report_never_comes_sends_no_later_toggle(sp1: Door) -> None:
    """The wait for the report of the Open's toggle ends after 2 s: a report long after, say of a
    move from the wall, sends nothing."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.bus(100)
    opener.expect("CLOSING", "STOPPED", presses=1)
    sp1.close()
    sp1.run(2100)
    assert sp1.logs("Door state callback expired", opener.mark), sp1.trace(opener.mark)
    sp1.opener("OPENING").run(3000)
    assert opener.presses == 1, sp1.trace(opener.mark)


class BlockedBeamOpener(ToggleOpener):
    """Something is in the beam: from a stop it only opens."""

    def _toggle(self, now: int) -> None:
        self.last_direction = -1
        super()._toggle(now)


def test_close_with_a_blocked_beam_gives_up(sp1: Door) -> None:
    """Opened, stopped, opened again: no more toggles, or the door would go on like that."""
    opener = BlockedBeamOpener(sp1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert opener.presses == 3, sp1.trace(opener.mark)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)


def test_cancelled_light_and_door_presses_keep_the_0x37_lock_press_gate(
    sp1: Door,
) -> None:
    """Behind a 0x37 panel a lock press goes out only in answer to the panel's poll, also with
    two presses called off ahead of it."""
    sp1.panel_0x37().rx(0x3A, 0x00).opener("STOPPED").open().run(1000)
    sp1.opener("CLOSING")  # queues the Open's second toggle
    m = sp1.mark()
    sp1.light("ON").light("OFF").close().toggle_lock().run(300)
    assert sp1.sent(m) == [], sp1.trace(m)
    sp1.rx(0x37)
    assert sp1.sent(m) == ["34"], sp1.trace(m)


def test_close_after_the_opens_second_toggle_reversed_the_door(sp1: Door) -> None:
    """Not reported yet: the Close waits for the report, then stops the door and closes it."""
    opener = ReversingOpener(sp1)
    sp1.open()
    opener.run(POLL_MS + 100)
    opener.expect("OPENING", "STOPPED", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


def test_close_at_closing_after_the_opens_second_toggle_reversed_the_door(
    sp1: Door,
) -> None:
    """The door still reads CLOSING, and is opening."""
    opener = ReversingOpener(sp1)
    sp1.open()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100)
    opener.expect("OPENING", "CLOSING", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


class NearOpenOpener(ToggleOpener):
    """Stopped a fraction of a step below the open limit: it gets there before the next poll."""

    def _gap(self) -> int:
        return 100 if self.position == FULL - 1 else super()._gap()


def test_close_closes_a_door_that_reached_open_before_the_next_report(
    sp1: Door,
) -> None:
    """Stopped on its way down just below the open limit: the toggle opens it all the way."""
    opener = NearOpenOpener(sp1, last_direction=-1)
    opener.position = FULL - 1
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert "OPENING" not in sp1.states(opener.mark), sp1.trace(opener.mark)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


def test_open_after_a_close_calls_off_the_closes_waiting_stop(sp1: Door) -> None:
    """The Close's first toggle opened the door, and a busy bus holds the one to stop it."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(100).run(2 * POLL_MS, busy=True)
    opener.expect("OPENING", "OPENING", presses=1)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_close_that_reuses_the_opens_waiting_press_polls_for_the_move(
    sp1: Door,
) -> None:
    """Behind a 0x37 panel a STOPPED report ends the status polls for a move while the press still
    waits; the Close that takes the press over needs them again."""
    sp1.panel_0x37().opener("STOPPED").open().run(100, busy=True).opener("STOPPED")
    assert not sp1.door_moving
    sp1.close().run(300)
    assert sp1.sent().count(DOOR_PRESS) == 1, sp1.trace()
    assert sp1.door_moving


def test_closes_last_toggle_polls_for_the_move_behind_a_0x37_panel(
    sp1_echo: Door,
) -> None:
    """It is queued on the STOPPED report that ends the status polls, and an ESP8266 drops the
    press's echo."""
    door = sp1_echo.panel_0x37().opener("STOPPED")
    m = door.mark()
    door.close().run(300).opener("OPENING").run(300).opener("STOPPED").run(300)
    assert door.sent(m).count(DOOR_PRESS) == 3, door.trace(m)
    assert door.door_moving


def test_open_after_the_closes_stop_toggle_before_its_report(sp1: Door) -> None:
    """The door still reads OPENING, and has stopped."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100)
    opener.expect("STOPPED", "OPENING", presses=2)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)


def test_open_calls_off_the_closes_last_toggle_and_opens_the_door(sp1: Door) -> None:
    """One poll has shown the door stopped, and a busy bus holds the toggle to close it."""
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100).run(POLL_MS, busy=True)
    opener.expect("STOPPED", "OPENING", presses=2)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)


DELAY_S = 5


def test_close_after_the_opens_second_toggle_waits_for_the_closing_delay(
    sp1_delay: Door,
) -> None:
    """The door reads CLOSING and has stopped: closing it again is a new move, with its warning."""
    opener = ToggleOpener(sp1_delay.closing_delay(DELAY_S))
    sp1_delay.open()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100)
    opener.expect("STOPPED", "CLOSING", presses=2)
    m = sp1_delay.mark()
    sp1_delay.close()
    opener.run(DELAY_S * 1000 - 100)
    assert "CLOSING" not in sp1_delay.states(m), sp1_delay.trace(m)
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1_delay.state) == ("CLOSED", "CLOSED"), sp1_delay.trace(m)


def test_close_of_a_closing_door_needs_no_closing_delay(sp1_delay: Door) -> None:
    """The Open's second toggle still waits: calling it off leaves the door closing."""
    opener = ToggleOpener(sp1_delay.closing_delay(DELAY_S))
    sp1_delay.open()
    opener.run(100).run(2 * POLL_MS, busy=True)
    opener.expect("CLOSING", "CLOSING", presses=1)
    sp1_delay.close()
    opener.run(TRAVEL_MS)
    assert (opener.state, sp1_delay.state) == ("CLOSED", "CLOSED"), sp1_delay.trace()
    assert opener.presses == 1, sp1_delay.trace(opener.mark)


def test_close_after_an_open_closes_the_door_after_the_closing_delay(
    sp1_delay: Door,
) -> None:
    opener = ToggleOpener(sp1_delay.closing_delay(DELAY_S))
    sp1_delay.open()
    opener.run(100)
    opener.expect("CLOSING", "STOPPED", presses=1)
    sp1_delay.close()
    opener.run(DELAY_S * 1000 + 3 * TRAVEL_MS)
    assert (opener.state, sp1_delay.state) == ("CLOSED", "CLOSED"), sp1_delay.trace()


def test_stop_calls_off_a_close_held_by_the_closing_delay(sp1_delay: Door) -> None:
    opener = ToggleOpener(sp1_delay.closing_delay(DELAY_S))
    sp1_delay.close()
    opener.run(1000)
    sp1_delay.stop()
    opener.run(2 * DELAY_S * 1000)
    assert opener.presses == 0, sp1_delay.trace(opener.mark)


def test_close_at_closed_starts_the_closing_delay_and_sends_nothing(
    sp1_delay: Door,
) -> None:
    """The door may be opened from the wall during the delay; still closed after it, no toggle goes
    out."""
    sp1_delay.closing_delay(DELAY_S).opener("CLOSED")
    m = sp1_delay.mark()
    sp1_delay.close().run(1000).stop()
    assert sp1_delay.logs("Delayed action cancelled", m), sp1_delay.trace(m)
    sp1_delay.close().run(2 * DELAY_S * 1000)
    assert DOOR_PRESS not in sp1_delay.sent(m), sp1_delay.trace(m)
