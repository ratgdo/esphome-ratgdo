"""Security+ 1.0 Close while the door opens, with no wall panel: ratgdo emulates one (#868).

Close while opening is a STOP toggle, then a second toggle once the door reports STOPPED. Without
a 0x37 panel a status counts once two 0x38 polls agree, and DoorControl drops the Close if that
has not happened STOP_ANSWER_WAIT_MS (2.5 s) after it. The emulated panel sends one byte
per 250 ms slot, and a queued byte (a press, a release, a status query) takes a poll's slot, so a
light or lock press sent with the Close pushes the confirming poll back.

FakeOpener answers ratgdo's polls on the bus from a door that soft stops: steady steps,
then growing gaps near each end.
"""

from __future__ import annotations

import pytest

from .door import SECPLUS1_STATUS, SOFT_STOP_GAPS, Door

# Step gaps of a full move: steady steps, then the opener slows down to arrive quietly
TRAVEL_GAPS = [150] * 40 + list(SOFT_STOP_GAPS)
FULL = len(TRAVEL_GAPS)

# How often the test reads the bus and answers ratgdo's polls
BUS_STEP = 10
# The emulation's first byte goes out 2 s after the search starts, then one byte every 250 ms
SLOT = 250
FIRST_SLOT = 2000
# Startup burst sent and CLOSED confirmed; a slot boundary
SETTLED = FIRST_SLOT + 24 * SLOT
# The door opens this long before the burst: ratgdo has confirmed OPENING by then
OPENING_FOR = 3000
# Long enough for any burst below to finish and the door to close from where it stopped
AFTER_BURST = 25000


class FakeOpener:
    """A Security+ 1.0 opener on the bus: a toggle press starts the door, stops it while it moves,
    and from a stop sends it back the other way; it answers the 0x38, 0x39 and 0x3A polls."""

    def __init__(self, sp1: Door) -> None:
        self.sp1 = sp1
        self.deaf = False  # ignores the toggle presses
        self.position = 0  # steps from closed
        self.direction = 0  # +1 opening, -1 closing, 0 at rest
        self.last_direction = -1
        self.next_step_at = 0
        self.light = False
        self.locked = False
        self.read = sp1.mark()

    @property
    def state(self) -> str:
        if self.direction:
            return "OPENING" if self.direction > 0 else "CLOSING"
        if self.position == FULL:
            return "OPEN"
        return "CLOSED" if self.position == 0 else "STOPPED"

    def _gap(self) -> int:
        """The gap before the next step: the slow ones are the last of the travel."""
        left = FULL - self.position if self.direction > 0 else self.position
        return TRAVEL_GAPS[FULL - left]

    def _move_to(self, now: int) -> None:
        while self.direction and now >= self.next_step_at:
            self.position += self.direction
            if self.position in (0, FULL):
                self.direction = 0
            else:
                self.next_step_at += self._gap()

    def _toggle(self, now: int) -> None:
        if self.direction:
            self.last_direction, self.direction = self.direction, 0
            return
        if self.position in (0, FULL):
            self.direction = 1 if self.position == 0 else -1
        else:
            self.direction = -self.last_direction
        self.last_direction = self.direction
        self.next_step_at = now + self._gap()

    def _answer(self, byte: str, now: int) -> None:
        self._move_to(now)
        if byte == "30" and not self.deaf:
            self._toggle(now)
        elif byte == "32":
            self.light = not self.light
        elif byte == "34":
            self.locked = not self.locked
        elif byte == "38":
            self.sp1.rx(0x38, SECPLUS1_STATUS[self.state])
        elif byte == "39":
            self.sp1.rx(0x39, 0x00)
        elif byte == "3A":
            self.sp1.rx(
                0x3A, (0x04 if self.light else 0) | (0 if self.locked else 0x08)
            )

    def bus(self, ms: int, *, busy: bool = False) -> FakeOpener:
        """ms of Secplus1::loop() and its timers, the opener answering each byte sent; busy: other
        traffic keeps the bus busy, so nothing goes out."""
        for _ in range(ms // BUS_STEP):
            self.sp1.run(BUS_STEP, busy=busy)
            if self.sp1.mark() != self.read:
                for event in self.sp1.since(self.read, "sent"):
                    self._answer(event.text, event.t)
                self.read = self.sp1.mark()
            self._move_to(self.sp1.now)
        return self


def _opening(sp1: Door, phase: int) -> FakeOpener:
    """Emulating the wall panel with the door closed, then Open: the door is opening OPENING_FOR
    + phase ms later, phase being where in the 750 ms poll cycle what follows starts."""
    opener = FakeOpener(sp1)
    sp1.start_wall_panel_search()
    opener.bus(SETTLED)
    assert sp1.state == "CLOSED", sp1.trace()
    sp1.open()
    opener.bus(OPENING_FOR + phase)
    assert opener.state == "OPENING", sp1.trace()
    assert sp1.state == "OPENING", sp1.trace()
    return opener


def _closed_after_the_close(sp1: Door, opener: FakeOpener, mark: int) -> None:
    opener.bus(AFTER_BURST)
    assert opener.state == "CLOSED", sp1.trace(mark)
    assert sp1.state == "CLOSED", sp1.trace(mark)
    assert not sp1.logs("did not answer the STOP", mark), sp1.trace(mark)


# Where in the 750 ms poll cycle the burst starts, in 10 ms steps
PHASES = range(0, 750, 10)


@pytest.mark.parametrize("phase", PHASES)
def test_close_alone_stops_then_closes(sp1_forced: Door, phase: int) -> None:
    """Close while opening: the STOP toggle, STOPPED confirmed by two polls, the close toggle."""
    opener = _opening(sp1_forced, phase)
    m = sp1_forced.mark()
    sp1_forced.close()
    _closed_after_the_close(sp1_forced, opener, m)


@pytest.mark.parametrize("phase", PHASES)
def test_close_and_light_stops_then_closes(sp1_forced: Door, phase: int) -> None:
    """The light press and its two releases take three slots after the STOP toggle; the Close
    still goes out once the door reports STOPPED."""
    opener = _opening(sp1_forced, phase)
    m = sp1_forced.mark()
    sp1_forced.close().light("TOGGLE")
    _closed_after_the_close(sp1_forced, opener, m)


@pytest.mark.parametrize("phase", PHASES)
def test_close_light_and_lock_stops_then_closes(sp1_forced: Door, phase: int) -> None:
    """The lock press takes one more slot; the Close still goes out once the door reports
    STOPPED."""
    opener = _opening(sp1_forced, phase)
    m = sp1_forced.mark()
    sp1_forced.close().light("TOGGLE").toggle_lock()
    _closed_after_the_close(sp1_forced, opener, m)


@pytest.mark.parametrize("phase", PHASES)
def test_light_and_lock_before_the_close_stops_then_closes(
    sp1_forced: Door, phase: int
) -> None:
    """The light and lock presses queued before the Close go out on the bus ahead of its STOP
    toggle, so they take no slot from the polls that confirm STOPPED."""
    opener = _opening(sp1_forced, phase)
    m = sp1_forced.mark()
    sp1_forced.light("TOGGLE")
    opener.bus(300)
    sp1_forced.toggle_lock()
    opener.bus(300)
    sp1_forced.close()
    _closed_after_the_close(sp1_forced, opener, m)
    sent = sp1_forced.sent(m)
    stop_toggle = sent.index("30")
    assert {"32", "34"} <= set(sent[:stop_toggle]), sp1_forced.trace(m)


# The STOP's wait ends this long after the Close at the latest, queued bytes included
UNANSWERED_BY = 6500


@pytest.mark.parametrize("phase", PHASES)
def test_unanswered_stop_still_expires(sp1_forced: Door, phase: int) -> None:
    """An opener that ignores the STOP toggle keeps opening: the wait for STOPPED still ends
    with the Close dropped, before the door reaches OPEN, and no second toggle goes out."""
    opener = _opening(sp1_forced, phase)
    opener.deaf = True
    m = sp1_forced.mark()
    sp1_forced.close().light("TOGGLE").toggle_lock()
    opener.bus(UNANSWERED_BY)
    assert sp1_forced.logs("did not answer the STOP", m), sp1_forced.trace(m)
    assert opener.state == "OPENING", sp1_forced.trace(m)
    opener.bus(AFTER_BURST)
    assert opener.state == "OPEN", sp1_forced.trace(m)
    assert sp1_forced.toggles(m) == 1, sp1_forced.trace(m)


@pytest.mark.parametrize("phase", PHASES)
def test_unanswered_bare_stop_keeps_its_first_expiry(
    sp1_forced: Door, phase: int
) -> None:
    """A Stop with nothing behind it keeps the expiry it got when its press went out: light and lock bytes
    after it do not restart it, so a Stop pressed again later is not swallowed for longer."""
    opener = _opening(sp1_forced, phase)
    opener.deaf = True
    m = sp1_forced.mark()
    sp1_forced.stop().light("TOGGLE").toggle_lock()
    opener.bus(UNANSWERED_BY)
    expired = sp1_forced.logs("nothing waits behind the STOP", m)
    pressed = next(e.t for e in sp1_forced.since(m, "sent") if e.text == "30")
    assert [e.t - pressed for e in expired] == [2500], sp1_forced.trace(m)


# A light press every this many ms: the light bytes take every emulation slot
MASH_EVERY = 300
MASH_FOR = 5000
# After the last press the queue drains: that press waits up to LIGHT_PRESS_SPACING (750 ms)
# and a slot, then its two releases take 500 ms; then the 2.5 s wait runs
DRAINED_AND_EXPIRED = 750 + 250 + 500 + 2500


def _mash_light(sp1: Door, opener: FakeOpener) -> None:
    """The light toggled every MASH_EVERY ms for MASH_FOR ms."""
    for _ in range(MASH_FOR // MASH_EVERY):
        sp1.light("TOGGLE")
        opener.bus(MASH_EVERY)


@pytest.mark.parametrize("phase", PHASES)
def test_close_then_light_mashed_still_closes(sp1_forced: Door, phase: int) -> None:
    """The light toggled every 300 ms after a Close while opening: the light bytes keep the
    polls back and the wait behind the STOP with them, and once the presses stop the polls
    confirm STOPPED and the Close goes out."""
    opener = _opening(sp1_forced, phase)
    m = sp1_forced.mark()
    sp1_forced.close()
    _mash_light(sp1_forced, opener)
    _closed_after_the_close(sp1_forced, opener, m)


@pytest.mark.parametrize("phase", PHASES)
def test_unanswered_stop_with_light_mashed_expires_once_the_presses_stop(
    sp1_forced: Door, phase: int
) -> None:
    """The same with an opener that ignores the STOP: the wait lasts while the presses keep
    coming, then ends with the Close dropped; no second toggle goes out and the door finishes
    its travel."""
    opener = _opening(sp1_forced, phase)
    opener.deaf = True
    m = sp1_forced.mark()
    sp1_forced.close()
    _mash_light(sp1_forced, opener)
    presses_end = sp1_forced.now
    opener.bus(DRAINED_AND_EXPIRED)
    expired = sp1_forced.logs("did not answer the STOP", m)
    assert [e.t > presses_end for e in expired] == [True], sp1_forced.trace(m)
    assert opener.state == "OPENING", sp1_forced.trace(m)
    opener.bus(AFTER_BURST)
    assert opener.state == "OPEN", sp1_forced.trace(m)
    assert sp1_forced.state == "OPEN", sp1_forced.trace(m)
    assert sp1_forced.toggles(m) == 1, sp1_forced.trace(m)
