"""Security+ 2.0 CommandQueue on its own: ordering, replacing, merging, eviction, room and
staleness, with no opener, line or door behind it."""

from __future__ import annotations

import pytest

from .door import Door

GET_STATUS = 0x080
LEARN = 0x181
LOCK = 0x18C
DOOR_ACTION = 0x280
LIGHT = 0x281
GET_PAIRED_DEVICES = 0x307
CLEAR_PAIRED_DEVICES = 0x30D
SET_TTC = 0x402
GET_OPENINGS = 0x48B
CLOSE, OPEN, TOGGLE, STOP = 0, 1, 2, 3
OFF, ON = 0, 1
SIZE = 12  # CommandQueue::SIZE

REPLACED, DROPPED, READ_STATUS = 1, 2, 4  # the Change bits harness.cpp returns


class Queue:
    """A CommandQueue in the harness, driven directly."""

    def __init__(self, door: Door) -> None:
        self.sp2 = door
        self.lib = door.lib
        self.h = door.h

    def _collect(self) -> None:
        self.sp2._collect()  # noqa: SLF001

    def add(  # noqa: PLR0913
        self,
        type_: int,
        nibble: int = 0,
        byte1: int = 0,
        byte2: int = 0,
        *,
        closes: bool = False,
        now: int = 0,
    ) -> int:
        change = self.lib.dc_cq_add(self.h, type_, nibble, byte1, byte2, closes, now)
        self._collect()
        return int(change)

    def door(self, action: int, *, closes: bool = False, now: int = 0) -> int:
        return self.add(DOOR_ACTION, action, 1, 1, closes=closes, now=now)

    def ttc(self, seconds: range) -> None:
        """One SET_TTC per value: commands that are never merged, to fill the queue with."""
        for value in seconds:
            self.add(SET_TTC, 0, 0, value)

    def call(self, name: str, *args: int) -> int:
        change = getattr(self.lib, f"dc_cq_{name}")(self.h, *args)
        self._collect()
        return int(change or 0)

    def contents(self) -> list[str]:
        mark = self.sp2.mark()
        self.lib.dc_cq_dump(self.h)
        self._collect()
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
    assert q.contents()[-1:] == [
        f"{'LIGHT' if type_ == LIGHT else 'LOCK'} nibble=0 byte1=0 byte2=0"
    ]
    assert len(q.contents()) == 1
    assert len(q.logs(": replaced", m)) == 1


def test_newer_door_command_replaces_queued_ones_and_reports_it(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(CLOSE) == REPLACED
    assert q.contents() == [door_entry(CLOSE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK, DOOR_ACTION])
def test_two_queued_toggles_cancel(q: Queue, type_: int) -> None:
    first = q.add(type_, TOGGLE)
    second = q.add(type_, TOGGLE)
    assert (first, second) == (0, DROPPED if type_ == DOOR_ACTION else READ_STATUS)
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


def test_toggle_behind_a_removed_absolute_command_goes_with_it(q: Queue) -> None:
    """ON then TOGGLE means OFF: dropping the ON drops its toggle too."""
    q.add(LIGHT, ON, now=0)
    q.add(LIGHT, TOGGLE, now=4000)
    assert q.call("drop_stale", 5100) == READ_STATUS
    assert q.contents() == []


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
    m = q.sp2.mark()
    q.ttc(range(SIZE + 1))
    assert q.logs("queue full", m) == ["W Dropping SET_TTC: queue full"]
    assert q.contents()[-1] == f"SET_TTC nibble=0 byte1=0 byte2={SIZE - 1}"


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_light_or_lock_dropped_from_a_full_queue_asks_for_a_read_back(
    q: Queue, type_: int
) -> None:
    q.ttc(range(SIZE))
    assert q.add(type_, ON) == READ_STATUS


def test_door_command_evicts_a_query_first(q: Queue) -> None:
    m = q.sp2.mark()
    q.add(LIGHT, ON)
    q.add(SET_TTC)
    q.add(GET_STATUS)
    q.ttc(range(1, SIZE - 2))
    assert q.door(OPEN) == 0
    assert q.logs("queue full", m) == ["W Dropping GET_STATUS: queue full"]
    assert q.contents()[0] == door_entry(OPEN)


def test_door_command_evicts_a_light_or_lock_next(q: Queue) -> None:
    m = q.sp2.mark()
    q.add(LOCK, ON)
    q.add(LOCK, TOGGLE)
    q.ttc(range(SIZE - 2))
    assert q.door(OPEN) == READ_STATUS
    assert q.logs("queue full", m) == [
        "W Dropping LOCK: queue full",
        "W Dropping LOCK: queue full",
    ]


def test_door_command_evicts_a_learn_pair_whole(q: Queue) -> None:
    m = q.sp2.mark()
    q.add(LEARN, 0)
    q.add(LEARN, 1)
    q.ttc(range(SIZE - 2))
    q.door(OPEN)
    assert q.logs("queue full", m) == [
        "W Dropping LEARN: queue full",
        "W Dropping LEARN: queue full",
    ]
    assert len(q.contents()) == SIZE - 1


def test_door_command_never_evicts_a_door_command(q: Queue) -> None:
    q.door(OPEN)
    q.ttc(range(SIZE - 1))
    q.door(TOGGLE)
    assert q.contents()[:2] == [door_entry(OPEN), door_entry(TOGGLE)]


@pytest.mark.parametrize(("needed", "fits"), [(SIZE - 3, True), (SIZE - 2, False)])
def test_has_room(q: Queue, needed: int, fits: bool) -> None:
    m = q.sp2.mark()
    q.ttc(range(3))
    assert bool(q.call("has_room", needed)) is fits
    assert len(q.logs("Command queue full", m)) == (0 if fits else 1)


def test_stale_drop_keeps_queries_and_other_commands(q: Queue) -> None:
    q.door(OPEN, now=0)
    q.add(LIGHT, ON, now=0)
    q.add(GET_STATUS, now=0)
    q.add(SET_TTC, now=0)
    assert q.call("drop_stale", 5000) == 0
    assert q.call("drop_stale", 5001) == DROPPED | READ_STATUS
    assert q.contents() == [
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "SET_TTC nibble=0 byte1=0 byte2=0",
    ]


def test_stale_drop_reads_a_stamp_from_after_now_as_fresh(q: Queue) -> None:
    q.add(LIGHT, ON, now=1000)
    assert q.call("drop_stale", 995) == 0
    assert len(q.contents()) == 1


def test_cancel_doors_leaves_the_rest(q: Queue) -> None:
    q.door(OPEN)
    q.add(LIGHT, ON)
    assert q.call("cancel_doors") == DROPPED
    assert q.call("cancel_doors") == 0
    assert q.contents() == ["LIGHT nibble=1 byte1=0 byte2=0"]


def test_drop_toggle_closes_leaves_a_user_toggle(q: Queue) -> None:
    q.door(TOGGLE, closes=True)
    assert q.call("drop_toggle_closes") == DROPPED
    q.door(TOGGLE)
    assert q.call("drop_toggle_closes") == 0
    assert q.contents() == [door_entry(TOGGLE)]


def test_pop_takes_the_front(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(LOCK, ON)
    q.call("pop")
    assert q.contents() == ["LOCK nibble=1 byte1=0 byte2=0"]
