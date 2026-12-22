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
def _sensor(request: pytest.FixtureRequest, sp1: Door) -> None:
    """A Close must not depend on whether an obstruction sensor was detected."""
    request.param(sp1)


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
            self.bus(BUS_STEP, busy=busy)
            self.ms += BUS_STEP
            if self.ms % POLL_MS == 0:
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


@known_bug("the Close adds a toggle, which stops the door the Open's toggle is closing")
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


@known_bug("the Close adds one toggle, which only stops the door")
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


@known_bug("the Open's queued toggle still goes out, and the Close adds its own")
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


@known_bug(
    "the Open's toggle, still waiting on a busy bus, goes out besides the Close's"
)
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


@known_bug(
    "a Close while the door reads CLOSING leaves the Open's queued toggle to go out"
)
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


@known_bug("the Close's one toggle opens a door the Open's second toggle stopped")
def test_close_after_the_opens_second_toggle_before_its_report(sp1: Door) -> None:
    """The second toggle stopped the door on its way down, so the next one opens it."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(POLL_MS + 100)
    opener.expect("STOPPED", "STOPPED", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


@known_bug("a Close while the door reads CLOSING sends nothing for a door just stopped")
def test_close_at_closing_after_the_opens_second_toggle(sp1: Door) -> None:
    """A busy bus held the second toggle until CLOSING was confirmed; it is out, unreported."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(100).run(2 * POLL_MS, busy=True).run(100)
    opener.expect("STOPPED", "CLOSING", presses=2)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)


@known_bug("both toggles go out: the first opens the door, the second stops it")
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


@known_bug("the Close's one toggle opens a door that was stopped on its way down")
def test_close_alone_closes_a_door_stopped_closing(sp1: Door) -> None:
    opener = ToggleOpener(sp1, last_direction=-1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)
