"""Security+ 1.0 press and release order on the bus. Every press ratgdo sends needs its release
before the next press, or the opener reads press, press, release as one long press and the second
command is lost.

Secplus1 keeps the bytes to send in pending_tx_, a priority queue ordered only by due time
(FirstToSend), and loop() sends the earliest due byte more than 200 ms after the last one. A press
is queued due now; its release is queued when the press goes out (enqueue_command_pair()), due
500 ms later for the door and 3500 ms later for the lock. The harness records what Secplus1Door
queues but has no queue of its own, so TransmitQueue below replays those records the way
secplus1.cpp sends them.

Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import heapq

import pytest

from .door import Door, known_bug

# loop(): a byte goes out only when more than 200 ms have passed since the last one
SEND_GAP = 201
# enqueue_command_pair(): the release each press queues when it goes out, and how much later
RELEASES = {
    "TOGGLE_DOOR_PRESS": ("TOGGLE_DOOR_RELEASE", 500),
    "TOGGLE_LIGHT_PRESS": ("TOGGLE_LIGHT_RELEASE", 500),
    "TOGGLE_LOCK_PRESS": ("TOGGLE_LOCK_RELEASE", 3500),
}


class TransmitQueue:
    """Secplus1's pending_tx_ and loop() on a wall panel that is not a 0x37 panel: the earliest
    due byte goes out first, more than 200 ms after the last one, and a press queues its release
    as it goes out. Bytes queued by the harness (its "tx" events) are read as they appear."""

    def __init__(self, sp1: Door) -> None:
        self.sp1 = sp1
        self.queued: list[tuple[int, int, str]] = []
        self.order = 0
        self.read = len(sp1.events)
        self.now = sp1.now
        self.last_sent = self.now - 1000
        self.sent: list[tuple[int, str]] = []

    def _push(self, due: int, name: str) -> None:
        heapq.heappush(self.queued, (due, self.order, name))
        self.order += 1

    def _collect(self) -> None:
        for event in self.sp1.since(self.read, "tx"):
            name, _, delay = event.text.partition(" in ")
            self._push(event.t + int(delay or 0), name)
        self.read = len(self.sp1.events)

    def toggle_lock(self) -> TransmitQueue:
        """Secplus1::toggle_lock(): a lock press due now. The harness does not build
        secplus1.cpp, so the lock press is queued here."""
        self._push(self.now, "TOGGLE_LOCK_PRESS")
        return self

    def run_until(self, until: int) -> TransmitQueue:
        self._collect()
        while (
            self.queued
            and max(self.queued[0][0], self.last_sent + SEND_GAP, self.now) <= until
        ):
            due, _, name = heapq.heappop(self.queued)
            sent_at = max(due, self.last_sent + SEND_GAP, self.now)
            self.sp1.wait(sent_at - self.now)
            self.now = self.last_sent = sent_at
            self.sent.append((sent_at, name))
            if name in RELEASES:
                release, after = RELEASES[name]
                self._push(sent_at + after, release)
            self._collect()
        self.sp1.wait(until - self.now)
        self.now = until
        return self

    def presses(self) -> list[str]:
        """The press and release bytes sent, by name, without the status queries."""
        return [name for _, name in self.sent if "PRESS" in name or "RELEASE" in name]

    def timed(self, start: int) -> list[tuple[int, str]]:
        """Each byte sent with the time it went out, from start."""
        return [(t - start, name) for t, name in self.sent]


def test_door_toggle_is_press_release_then_status_query(sp1: Door) -> None:
    """The model sends main's bytes for a single toggle: the press at once, its release 500 ms
    later, and the status query Secplus1Door queues for 600 ms once 200 ms have passed after the
    release."""
    sp1.opener("CLOSED")
    queue = TransmitQueue(sp1)
    start = queue.now
    sp1.toggle()
    queue.run_until(start + 3000)
    assert queue.timed(start) == [
        (0, "TOGGLE_DOOR_PRESS"),
        (500, "TOGGLE_DOOR_RELEASE"),
        (701, "QUERY_DOOR_STATUS"),
    ]


def test_lock_toggle_is_press_then_release(sp1: Door) -> None:
    """The model sends main's bytes for a lock toggle: the press at once, its release 3.5 s later."""
    queue = TransmitQueue(sp1)
    start = queue.now
    queue.toggle_lock().run_until(start + 5000)
    assert queue.timed(start) == [
        (0, "TOGGLE_LOCK_PRESS"),
        (3500, "TOGGLE_LOCK_RELEASE"),
    ]


@known_bug(
    "pending_tx_ orders by due time only: the second press is due before the first release"
)
@pytest.mark.parametrize("second_after", [100, 300])
def test_second_door_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second toggle while the first press's release waits must go out after that release."""
    sp1.opener("CLOSED")
    queue = TransmitQueue(sp1)
    start = queue.now
    m = sp1.mark()
    sp1.toggle()
    queue.run_until(start + second_after)
    sp1.toggle()
    queue.run_until(start + 5000)
    assert queue.presses() == [
        "TOGGLE_DOOR_PRESS",
        "TOGGLE_DOOR_RELEASE",
        "TOGGLE_DOOR_PRESS",
        "TOGGLE_DOOR_RELEASE",
    ], f"{queue.timed(start)}\n{sp1.trace(m)}"


@known_bug(
    "pending_tx_ orders by due time only: the second press is due before the first release"
)
@pytest.mark.parametrize("second_after", [100, 300])
def test_second_lock_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second lock toggle while the first press's release waits must go out after that
    release."""
    queue = TransmitQueue(sp1)
    start = queue.now
    queue.toggle_lock().run_until(start + second_after)
    queue.toggle_lock().run_until(start + 10000)
    assert queue.presses() == [
        "TOGGLE_LOCK_PRESS",
        "TOGGLE_LOCK_RELEASE",
        "TOGGLE_LOCK_PRESS",
        "TOGGLE_LOCK_RELEASE",
    ], queue.timed(start)
