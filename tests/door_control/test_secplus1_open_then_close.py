"""Security+ 1.0: a Close pressed right after an Open from STOPPED. The door has one toggle button,
so that Open takes up to three toggles: the first closes the door, and the later ones follow the
states the opener reports. The Close is the last press, so the door must end closed.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import pytest

from .door import SECPLUS1_STATUS, Door, known_bug

if TYPE_CHECKING:
    from collections.abc import Callable

DOOR_PRESS = "30"
POLL_MS = 250
TRAVEL_MS = 6000
STATUS_OF = {"STOPPED_OPENING": "STOPPED", "STOPPED_CLOSING": "STOPPED"}


@pytest.fixture(
    autouse=True,
    params=[lambda door: door, Door.obstruction_sensor],
    ids=["no-sensor", "sensor"],
)
def _sensor(request: pytest.FixtureRequest, sp1: Door) -> None:
    """A Close must not depend on whether an obstruction sensor was detected."""
    detect: Callable[[Door], Door] = request.param
    detect(sp1)


class ToggleOpener:
    """An opener with one toggle button, polled every POLL_MS. A toggle stops a moving door, and
    starts a door at rest the other way."""

    AFTER_TOGGLE = {
        "OPEN": "CLOSING",
        "CLOSED": "OPENING",
        "OPENING": "STOPPED_OPENING",
        "STOPPED_OPENING": "CLOSING",
        "CLOSING": "STOPPED_CLOSING",
        "STOPPED_CLOSING": "OPENING",
    }
    STEP = {"OPENING": 1, "CLOSING": -1}
    AT_LIMIT = {0: "CLOSED", TRAVEL_MS: "OPEN"}

    def __init__(self, door: Door, state: str = "STOPPED_OPENING") -> None:
        """Stopped half way, on its way up unless state says otherwise, and confirmed so."""
        self.door = door
        self.state = state
        self.position = TRAVEL_MS // 2
        self.ms = 0
        door.opener("STOPPED")
        self.mark = door.mark()

    @property
    def presses(self) -> int:
        """Door presses that reached the opener."""
        return self.door.sent(self.mark).count(DOOR_PRESS)

    def run(self, ms: int, *, busy: bool = False) -> ToggleOpener:
        for _ in range(ms):
            before = self.presses
            self.door.run(1, busy=busy)
            for _ in range(self.presses - before):
                self.state = self.AFTER_TOGGLE[self.state]
            self.position += self.STEP.get(self.state, 0)
            self.state = self.AT_LIMIT.get(self.position, self.state)
            self.ms += 1
            for _ in range(self.ms % POLL_MS == 0):
                self.door.status(SECPLUS1_STATUS[STATUS_OF.get(self.state, self.state)])
        return self


def test_open_from_stopped_opens_the_door(sp1: Door) -> None:
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("OPEN", "OPEN"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


def test_close_from_stopped_closes_the_door(sp1: Door) -> None:
    opener = ToggleOpener(sp1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@known_bug("the Close adds a toggle, which stops the door the Open's toggle is closing")
def test_close_before_the_first_closing_report(sp1: Door) -> None:
    """The Open's toggle went out, and no report has shown yet what it did."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(100)
    assert opener.presses == 1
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
    opener = ToggleOpener(sp1, "STOPPED_CLOSING")
    sp1.open()
    opener.run(100)
    assert (opener.state, opener.presses) == ("OPENING", 1)
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 3, sp1.trace(opener.mark)


@known_bug("the Open's queued toggle still goes out, and the Close adds its own")
def test_close_between_the_first_closing_report_and_its_confirmation(
    sp1: Door,
) -> None:
    """The first CLOSING queued the Open's second toggle, not sent yet, and the door still reads
    STOPPED."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(POLL_MS)
    assert (opener.state, sp1.state) == ("CLOSING", "STOPPED")
    assert opener.presses == 1
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@known_bug(
    "the Open's toggle, still waiting on a busy bus, goes out besides the Close's"
)
def test_close_before_the_opens_toggle_went_out(sp1: Door) -> None:
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(100, busy=True)
    assert opener.presses == 0
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@known_bug(
    "a Close while the door reads CLOSING leaves the Open's queued toggle to go out"
)
def test_close_at_closing_calls_off_the_opens_waiting_toggle(sp1: Door) -> None:
    """A busy bus holds the Open's second toggle until CLOSING is confirmed."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(100).run(2 * POLL_MS, busy=True)
    assert (opener.state, sp1.state) == ("CLOSING", "CLOSING")
    assert opener.presses == 1
    sp1.close()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("CLOSED", "CLOSED"), sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


def test_stop_between_the_first_closing_report_and_its_confirmation(sp1: Door) -> None:
    """The Open's second toggle is the one that stops the door: the Stop leaves it queued."""
    opener = ToggleOpener(sp1)
    sp1.open()
    opener.run(POLL_MS)
    assert opener.presses == 1
    sp1.stop()
    opener.run(3 * TRAVEL_MS)
    assert (opener.state, sp1.state) == ("STOPPED_CLOSING", "STOPPED"), sp1.trace(
        opener.mark
    )
    assert opener.presses == 2, sp1.trace(opener.mark)
