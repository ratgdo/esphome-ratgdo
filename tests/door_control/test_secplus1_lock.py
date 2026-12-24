"""Security+ 1.0 lock commands (#839). The lock has one button: a press changes it, and is held for
3.5 s. ratgdo reads the state from the polls the wall panel sends, and two in a row confirm it.

The last lock command must win, whatever is still waiting to go out or to be reported.
"""

from __future__ import annotations

import pytest

from .door import Door

LOCK_PRESS = "34"
LOCK_RELEASE = "35"
QUERY_OTHER_STATUS = 0x3A
ANSWER = {"UNLOCKED": 0x08, "LOCKED": 0x00}
STEP_MS = 10
POLL_MS = 750


class LockOpener:
    """Changes the lock on each press that is not the one still held, and answers the polls."""

    def __init__(self, sp1: Door, state: str) -> None:
        self.sp1 = sp1
        self.state = state
        self.held = False
        self.ms = 0
        self.poll().poll()
        self.mark = self.read = sp1.mark()

    @property
    def presses(self) -> int:
        return self.sp1.sent(self.mark).count(LOCK_PRESS)

    def poll(self) -> LockOpener:
        self.sp1.rx(QUERY_OTHER_STATUS, ANSWER[self.state])
        return self

    def _hear(self, byte: str) -> None:
        if byte == LOCK_PRESS and not self.held:
            self.state = "UNLOCKED" if self.state == "LOCKED" else "LOCKED"
        self.held = byte == LOCK_PRESS or (self.held and byte != LOCK_RELEASE)

    def run(self, ms: int, *, busy: bool = False) -> LockOpener:
        for _ in range(ms // STEP_MS):
            self.sp1.run(STEP_MS, busy=busy)
            for byte in self.sp1.sent(self.read):
                self._hear(byte)
            self.read = self.sp1.mark()
            self.ms += STEP_MS
            if self.ms % POLL_MS == 0:
                self.poll()
        return self


SETTLED_MS = 20000

COMMANDS = [("UNLOCKED", "LOCK", "UNLOCK"), ("LOCKED", "UNLOCK", "LOCK")]
commands = pytest.mark.parametrize(("start", "change", "back"), COMMANDS)


@commands
def test_lock_command_is_one_press(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@commands
def test_lock_command_for_the_present_state_sends_nothing(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(back)
    opener.run(SETTLED_MS)
    assert opener.presses == 0, sp1.trace(opener.mark)


@commands
def test_lock_toggle_is_one_press(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock("TOGGLE")
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@commands
def test_repeated_lock_command_before_the_first_goes_out_is_one_press(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(100, busy=True)
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@commands
def test_repeated_lock_command_before_the_state_is_reported_is_one_press(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(300)
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@commands
def test_opposite_command_before_the_first_goes_out_calls_it_off(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(100, busy=True)
    sp1.sp1_lock(back)
    opener.run(SETTLED_MS)
    assert opener.state == start, sp1.trace(opener.mark)
    assert opener.presses == 0, sp1.trace(opener.mark)


@commands
def test_opposite_command_before_the_state_is_reported_changes_it_back(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(300)
    sp1.sp1_lock(back)
    opener.run(SETTLED_MS)
    assert opener.state == start, sp1.trace(opener.mark)
    assert opener.presses == 2, sp1.trace(opener.mark)


def test_two_unsent_lock_toggles_cancel(sp1: Door) -> None:
    opener = LockOpener(sp1, "UNLOCKED")
    sp1.sp1_lock("TOGGLE")
    opener.run(100, busy=True)
    sp1.sp1_lock("TOGGLE")
    opener.run(SETTLED_MS)
    assert opener.presses == 0, sp1.trace(opener.mark)


@commands
def test_old_state_is_not_published_while_the_press_waits(
    sp1: Door, start: str, change: str, back: str
) -> None:
    """The lock entity shows the state asked for at once; the old one would make it jump back."""
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(2 * POLL_MS, busy=True)
    assert sp1.reports(opener.mark, "lock") == [], sp1.trace(opener.mark)
    opener.run(SETTLED_MS)
    assert sp1.reports(opener.mark, "lock")[-1] == f"lock {change}ED"


@commands
def test_third_command_before_the_first_goes_out_sends_its_press(
    sp1: Door, start: str, change: str, back: str
) -> None:
    """The second calls the press off, the third sends it after all."""
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(50, busy=True)
    sp1.sp1_lock(back)
    opener.run(50, busy=True)
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    assert opener.presses == 1, sp1.trace(opener.mark)


@commands
def test_a_status_that_lags_the_press_is_not_published(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(500)
    assert opener.presses == 1, sp1.trace(opener.mark)
    old = ANSWER[start]
    sp1.rx(QUERY_OTHER_STATUS, old).rx(QUERY_OTHER_STATUS, old)
    opener.run(SETTLED_MS)
    assert set(sp1.reports(opener.mark, "lock")) == {f"lock {change}ED"}


@commands
def test_a_press_the_opener_ignored_shows_the_real_state_again(
    sp1: Door, start: str, change: str, back: str
) -> None:
    opener = LockOpener(sp1, start)
    opener.held = True  # the opener reads the press as one already held
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.presses == 1, sp1.trace(opener.mark)
    assert set(sp1.reports(opener.mark, "lock")) == {f"lock {start}"}
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)


@commands
def test_a_press_called_off_keeps_the_release_before_it(
    sp1: Door, start: str, change: str, back: str
) -> None:
    """The third command calls off the second one's press while the first one is still held."""
    opener = LockOpener(sp1, start)
    sp1.sp1_lock(change)
    opener.run(300)
    sp1.sp1_lock(back)
    opener.run(300)
    sp1.sp1_lock(change)
    opener.run(SETTLED_MS)
    assert opener.state == f"{change}ED", sp1.trace(opener.mark)
    sent = [b for b in sp1.sent(opener.mark) if b in (LOCK_PRESS, LOCK_RELEASE)]
    assert sent == [LOCK_PRESS, LOCK_RELEASE], sp1.trace(opener.mark)
