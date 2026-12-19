"""Security+ 2.0 CommandQueue on its own: ordering, replacing, cancelling and merging, with no
opener, line or door behind it."""

from __future__ import annotations

import pytest

from .door import (
    CLEAR_PAIRED_DEVICES,
    CLOSE,
    DOOR_ACTION,
    GET_OPENINGS,
    GET_PAIRED_DEVICES,
    GET_STATUS,
    LIGHT,
    LOCK,
    OPEN,
    SET_TTC,
    STOP,
    TOGGLE,
    Door,
)

OFF, ON = 0, 1
REPLACED, DROPPED, READ_BACK = 1, 2, 4  # CommandQueue's change bits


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
        read_back: bool = False,
    ) -> int:
        change = int(
            self.lib.dc_cq_add(
                self.h, type_, nibble, byte1, byte2, 2 if closes else 0, read_back
            )
        )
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
        return [e.text for e in self.sp2.logs(needle, mark)]


@pytest.fixture
def q(sp2: Door) -> Queue:
    return Queue(sp2)


def door_entry(action: int, *, closes: bool = False) -> str:
    return f"DOOR_ACTION nibble={action} byte1=1 byte2=1" + (
        " closes" if closes else ""
    )


def test_door_commands_go_ahead_of_other_kinds(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(GET_STATUS)
    q.door(OPEN)
    q.add(LOCK, ON)
    q.door(TOGGLE)
    assert q.contents() == [
        door_entry(OPEN),
        door_entry(TOGGLE),
        "LIGHT nibble=1 byte1=0 byte2=0",
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "LOCK nibble=1 byte1=0 byte2=0",
    ]


@pytest.mark.parametrize("type_", [LIGHT, LOCK], ids=["LIGHT", "LOCK"])
def test_newer_absolute_command_replaces_queued_ones(q: Queue, type_: int) -> None:
    m = q.sp2.mark()
    q.add(type_, ON)
    assert q.add(type_, OFF) == 0
    assert [c.split(" nibble=")[1][0] for c in q.contents()] == ["0"]
    assert len(q.logs(": replaced", m)) == 1


def test_newer_door_command_replaces_queued_ones_and_reports_it(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(CLOSE) == REPLACED
    assert q.contents() == [door_entry(CLOSE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK, DOOR_ACTION])
def test_two_queued_toggles_cancel(q: Queue, type_: int) -> None:
    first = q.add(type_, TOGGLE)
    second = q.add(type_, TOGGLE)
    assert (first, second) == (0, DROPPED if type_ == DOOR_ACTION else READ_BACK)
    assert q.contents() == []


@pytest.mark.parametrize("type_", [LIGHT, LOCK, DOOR_ACTION])
def test_toggle_queues_behind_an_absolute_command(q: Queue, type_: int) -> None:
    """ON then TOGGLE ends OFF: the toggle does not replace the ON."""
    q.add(type_, ON)
    q.add(type_, TOGGLE)
    assert [e.split(" nibble=")[1][0] for e in q.contents()] == ["1", "2"]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_absolute_command_replaces_a_queued_toggle(q: Queue, type_: int) -> None:
    q.add(type_, TOGGLE)
    q.add(type_, ON)
    assert len(q.contents()) == 1
    assert " nibble=1 " in q.contents()[0]


def test_toggle_sent_for_a_close_replaces_like_a_close(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(TOGGLE, closes=True) == REPLACED
    assert q.door(TOGGLE, closes=True) == REPLACED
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
    """The last slot is kept for a door command and the one before for a read-back: other
    commands stop two short of full."""
    size = q.sp2.queue_size
    m = q.sp2.mark()
    q.ttc(range(size - 1))
    assert q.logs("queue full", m) == ["W Command queue full, dropping SET_TTC"]
    assert len(q.contents()) == size - 2
    assert q.contents()[-1] == f"SET_TTC nibble=0 byte1=0 byte2={size - 3}"


def test_read_back_takes_the_slot_before_the_last(q: Queue) -> None:
    size = q.sp2.queue_size
    q.ttc(range(size))
    q.add(GET_STATUS)
    assert len(q.contents()) == size - 2
    q.add(GET_STATUS, read_back=True)
    assert q.contents()[-1] == "GET_STATUS nibble=0 byte1=0 byte2=0"
    assert len(q.contents()) == size - 1


def test_stop_into_a_full_queue_of_other_commands_fits(q: Queue) -> None:
    size = q.sp2.queue_size
    q.ttc(range(size))
    q.add(GET_STATUS, read_back=True)
    assert q.door(STOP) == 0
    assert q.contents()[0] == "DOOR_ACTION nibble=3 byte1=1 byte2=1"
    assert len(q.contents()) == size


@pytest.mark.parametrize(
    ("type_", "change"), [(LIGHT, READ_BACK), (LOCK, READ_BACK), (SET_TTC, 0)]
)
def test_light_or_lock_refused_by_a_full_queue_asks_for_a_read_back(
    q: Queue, type_: int, change: int
) -> None:
    q.ttc(range(q.sp2.queue_size))
    assert q.add(type_, OPEN) == change


def test_door_command_refused_by_a_full_queue_is_reported_dropped(q: Queue) -> None:
    """Only a toggle behind an absolute command can find it full; DoorControl hears of it."""
    size = q.sp2.queue_size
    q.ttc(range(size))
    q.add(GET_STATUS, read_back=True)
    q.door(OPEN)
    m = q.sp2.mark()
    assert q.door(TOGGLE) == DROPPED
    assert q.logs("queue full", m) == ["W Command queue full, dropping DOOR_ACTION"]
    assert len(q.contents()) == size


def test_cancel_doors_leaves_the_rest(q: Queue) -> None:
    q.door(OPEN)
    q.add(LIGHT, ON)
    assert q.call("cancel_doors") == DROPPED
    assert q.call("cancel_doors") == 0
    assert q.contents() == ["LIGHT nibble=1 byte1=0 byte2=0"]


def test_pop_takes_the_front(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(LOCK, ON)
    q.call("pop")
    assert q.contents() == ["LOCK nibble=1 byte1=0 byte2=0"]
