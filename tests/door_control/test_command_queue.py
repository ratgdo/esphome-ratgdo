"""Security+ 2.0 CommandQueue on its own: the door slot, replacing, cancelling and merging, with no
opener, line or door behind it."""

from __future__ import annotations

import pytest

from .door import (
    CLEAR_PAIRED_DEVICES,
    CLOSE,
    DOOR_ACTION,
    DOOR_REMOVED,
    GET_OPENINGS,
    GET_PAIRED_DEVICES,
    GET_STATUS,
    LIGHT,
    LOCK,
    OFF,
    ON,
    OPEN,
    SET_TTC,
    STOP,
    TOGGLE,
    Door,
    press_nibble,
)


class Queue:
    """A CommandQueue in the harness, driven directly."""

    def __init__(self, door: Door) -> None:
        self.sp2 = door
        self.lib = door.lib
        self.h = door.h

    def add(
        self,
        type_: int,
        nibble: int = 0,
        byte1: int = 0,
        byte2: int = 0,
        *,
        closes: bool = False,
    ) -> int:
        change = int(self.lib.dc_cq_add(self.h, type_, nibble, byte1, byte2, closes))
        self.sp2._collect()  # noqa: SLF001
        return change

    def door(self, action: int, *, closes: bool = False) -> int:
        return self.add(DOOR_ACTION, action, 1, 1, closes=closes)

    def ttc(self, seconds: range) -> None:
        for value in seconds:
            self.add(SET_TTC, 0, 0, value)

    def call(self, name: str) -> int:
        change = getattr(self.lib, f"dc_cq_{name}")(self.h)
        self.sp2._collect()  # noqa: SLF001
        return int(change or 0)

    def contents(self) -> list[str]:
        mark = self.sp2.mark()
        self.lib.dc_cq_dump(self.h)
        self.sp2._collect()  # noqa: SLF001
        return [e.text for e in self.sp2.since(mark, "cq")]

    def logs(self, needle: str, mark: int = 0) -> list[str]:
        return self.sp2.log_texts(needle, mark)


@pytest.fixture
def q(sp2: Door) -> Queue:
    return Queue(sp2)


def door_entry(action: int, *, closes: bool = False) -> str:
    return f"DOOR_ACTION nibble={action} byte1=1 byte2=1" + (
        " closes" if closes else ""
    )


def test_door_command_goes_ahead_of_other_kinds(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(GET_STATUS)
    q.door(OPEN)
    q.add(LOCK, ON)
    assert q.contents() == [
        door_entry(OPEN),
        "LIGHT nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "LOCK nibble=1 byte1=0 byte2=0",
    ]


@pytest.mark.parametrize(("type_", "name"), [(LIGHT, "LIGHT"), (LOCK, "LOCK")])
def test_newer_absolute_command_replaces_queued_ones(
    q: Queue, type_: int, name: str
) -> None:
    m = q.sp2.mark()
    q.add(type_, ON)
    assert q.add(type_, OFF) == 0
    assert [press_nibble(c) for c in q.contents()] == [OFF]
    assert q.logs("Removing queued", m) == [f"D Removing queued {name}"]


def test_newer_door_command_replaces_queued_ones_and_reports_it(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(CLOSE) == DOOR_REMOVED
    assert q.contents() == [door_entry(CLOSE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_toggles_of_an_unknown_state_all_queue(q: Queue, type_: int) -> None:
    """Toggles only reach the queue while the state is unknown: each one goes out."""
    assert q.add(type_, TOGGLE) == 0
    assert q.add(type_, TOGGLE) == 0
    assert [press_nibble(e) for e in q.contents()] == [TOGGLE, TOGGLE]


def test_door_toggle_replaces_a_queued_door_toggle(q: Queue) -> None:
    """DoorControl calls off a Toggle not yet sent before it queues another; the queue only
    keeps the last door command."""
    assert q.door(TOGGLE) == 0
    assert q.door(TOGGLE) == DOOR_REMOVED
    assert q.contents() == [door_entry(TOGGLE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_toggle_queues_behind_an_absolute_command(q: Queue, type_: int) -> None:
    """ON then TOGGLE ends OFF: the toggle does not replace the ON."""
    q.add(type_, ON)
    q.add(type_, TOGGLE)
    assert [press_nibble(e) for e in q.contents()] == [ON, TOGGLE]


def test_door_toggle_replaces_a_queued_absolute_command(q: Queue) -> None:
    """One door command waits: the last one pressed."""
    q.door(OPEN)
    assert q.door(TOGGLE) == DOOR_REMOVED
    assert q.contents() == [door_entry(TOGGLE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_absolute_command_replaces_a_queued_toggle(q: Queue, type_: int) -> None:
    q.add(type_, TOGGLE)
    q.add(type_, ON)
    assert [press_nibble(e) for e in q.contents()] == [ON]


def test_toggle_sent_for_a_close_replaces_like_a_close(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(TOGGLE, closes=True) == DOOR_REMOVED
    assert q.door(TOGGLE, closes=True) == DOOR_REMOVED
    assert q.contents() == [door_entry(TOGGLE, closes=True)]


def test_repeated_queries_merge_only_at_the_tail(q: Queue) -> None:
    """A query behind another command reads what that command changed, so it is kept."""
    q.add(GET_STATUS)
    q.add(GET_OPENINGS)
    q.add(GET_STATUS)
    q.add(GET_OPENINGS)
    q.add(LIGHT, ON)
    q.add(GET_STATUS)
    assert q.contents() == [
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        "LIGHT nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
    ]


def test_query_after_a_clear_is_kept(q: Queue) -> None:
    q.add(GET_PAIRED_DEVICES, 1)
    q.add(CLEAR_PAIRED_DEVICES, 0)
    q.add(GET_PAIRED_DEVICES, 1)
    assert len(q.contents()) == 3


def test_full_queue_drops_the_new_command(q: Queue) -> None:
    size = q.sp2.queue_size
    m = q.sp2.mark()
    q.ttc(range(size + 1))
    assert q.logs("Queue full", m) == ["W Queue full, dropping SET_TTC"]
    assert len(q.contents()) == size
    assert q.contents()[-1] == f"SET_TTC nibble=0 byte1=0 byte2={size - 1}"
    assert q.add(LIGHT, ON) == 0


def test_door_command_fits_a_full_queue(q: Queue) -> None:
    """The door command has its own slot: a Stop always fits."""
    size = q.sp2.queue_size
    q.ttc(range(size))
    m = q.sp2.mark()
    assert q.door(STOP) == 0
    assert q.logs("Queue full", m) == []
    assert q.contents()[0] == door_entry(STOP)
    assert len(q.contents()) == size + 1


def test_cancel_door_leaves_the_rest(q: Queue) -> None:
    q.door(OPEN)
    q.add(LIGHT, ON)
    assert q.call("cancel_door") == DOOR_REMOVED
    assert q.call("cancel_door") == 0
    assert q.contents() == ["LIGHT nibble=1 byte1=0 byte2=0"]


def test_pop_takes_the_door_command_then_the_front(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(LOCK, ON)
    q.door(OPEN)
    q.call("pop")
    assert q.contents() == [
        "LIGHT nibble=1 byte1=0 byte2=0",
        "LOCK nibble=1 byte1=0 byte2=0",
    ]
    q.call("pop")
    assert q.contents() == ["LOCK nibble=1 byte1=0 byte2=0"]
