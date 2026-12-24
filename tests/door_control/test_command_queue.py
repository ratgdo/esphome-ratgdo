"""Security+ 2.0 CommandQueue on its own: the door slot, replacing, cancelling and merging, with no
opener, line or door behind it."""

from __future__ import annotations

import pytest

from .door import (
    CLEAR_PAIRED_DEVICES,
    CLOSE,
    DOOR_ACTION,
    GET_BATTERY,
    GET_OPENINGS,
    GET_PAIRED_DEVICES,
    GET_STATUS,
    LIGHT,
    LOCK,
    NO_DOOR_ACTION,
    OFF,
    ON,
    OPEN,
    STATUS_QUERY_PACKET,
    STOP,
    TOGGLE,
    TTC_GET_STATE,
    TTC_SET_LIMIT,
    TTC_STATE,
    Door,
    press_nibble,
    press_packet,
    ttc_filler,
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
    ) -> int:
        """The DoorAction of the door command it removed, NO_DOOR_ACTION for none."""
        removed = int(self.lib.dc_cq_add(self.h, type_, nibble, byte1, byte2))
        self.sp2._collect()  # noqa: SLF001
        return removed

    def door(self, action: int) -> int:
        return self.add(DOOR_ACTION, action, 1, 1)

    def ttc(self, seconds: range) -> None:
        for value in seconds:
            self.add(*ttc_filler(value))

    def call(self, name: str) -> int:
        removed = getattr(self.lib, f"dc_cq_{name}")(self.h)
        self.sp2._collect()  # noqa: SLF001
        return int(removed if removed is not None else NO_DOOR_ACTION)

    def contents(self) -> list[str]:
        mark = self.sp2.mark()
        self.lib.dc_cq_dump(self.h)
        self.sp2._collect()  # noqa: SLF001
        return [e.text for e in self.sp2.since(mark, "cq")]


@pytest.fixture
def q(sp2: Door) -> Queue:
    return Queue(sp2)


def test_door_command_goes_ahead_of_other_kinds(q: Queue) -> None:
    q.add(LIGHT, ON)
    q.add(GET_STATUS)
    q.door(OPEN)
    q.add(LOCK, ON)
    assert q.contents() == [
        press_packet(OPEN),
        "LIGHT nibble=1 byte1=0 byte2=0",
        STATUS_QUERY_PACKET,
        "LOCK nibble=1 byte1=0 byte2=0",
    ]


@pytest.mark.parametrize(("type_", "name"), [(LIGHT, "LIGHT"), (LOCK, "LOCK")])
def test_newer_absolute_command_replaces_queued_ones(
    q: Queue, type_: int, name: str
) -> None:
    m = q.sp2.mark()
    q.add(type_, ON)
    assert q.add(type_, OFF) == NO_DOOR_ACTION
    assert [press_nibble(c) for c in q.contents()] == [OFF]
    assert q.sp2.log_texts("Removing queued", m) == [f"D Removing queued {name}"]


def test_newer_door_command_replaces_queued_ones_and_reports_it(q: Queue) -> None:
    q.door(OPEN)
    assert q.door(CLOSE) == OPEN
    assert q.contents() == [press_packet(CLOSE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_toggles_of_an_unknown_state_all_queue(q: Queue, type_: int) -> None:
    """Toggles only reach the queue while the state is unknown: each one goes out."""
    assert q.add(type_, TOGGLE) == NO_DOOR_ACTION
    assert q.add(type_, TOGGLE) == NO_DOOR_ACTION
    assert [press_nibble(e) for e in q.contents()] == [TOGGLE, TOGGLE]


def test_door_toggle_replaces_a_queued_door_toggle(q: Queue) -> None:
    """DoorControl calls off a Toggle not yet sent before it queues another; the queue only
    keeps the last door command."""
    assert q.door(TOGGLE) == NO_DOOR_ACTION
    assert q.door(TOGGLE) == TOGGLE
    assert q.contents() == [press_packet(TOGGLE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_toggle_queues_behind_an_absolute_command(q: Queue, type_: int) -> None:
    """ON then TOGGLE ends OFF: the toggle does not replace the ON."""
    q.add(type_, ON)
    q.add(type_, TOGGLE)
    assert [press_nibble(e) for e in q.contents()] == [ON, TOGGLE]


def test_door_toggle_replaces_a_queued_absolute_command(q: Queue) -> None:
    """One door command waits: the last one pressed."""
    q.door(OPEN)
    assert q.door(TOGGLE) == OPEN
    assert q.contents() == [press_packet(TOGGLE)]


@pytest.mark.parametrize("type_", [LIGHT, LOCK])
def test_absolute_command_replaces_a_queued_toggle(q: Queue, type_: int) -> None:
    q.add(type_, TOGGLE)
    q.add(type_, ON)
    assert [press_nibble(e) for e in q.contents()] == [ON]


def test_repeated_queries_merge_only_at_the_tail(q: Queue) -> None:
    """A query behind another command reads what that command changed, so it is kept."""
    q.add(GET_STATUS)
    q.add(GET_OPENINGS)
    q.add(GET_STATUS)
    q.add(GET_OPENINGS)
    q.add(LIGHT, ON)
    q.add(GET_STATUS)
    assert q.contents() == [
        STATUS_QUERY_PACKET,
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        "LIGHT nibble=1 byte1=0 byte2=0",
        STATUS_QUERY_PACKET,
    ]


# Each command's two query meanings, kept apart: a repeat at the tail is dropped (CommandQueue's
# WhenQueued::DROP_REPEAT, so one copy is left of two), and one left unanswered during a sync
# moves the rolling code on (Secplus2Door::is_sync_probe)
JUMP = ["W Sync unanswered, rolling code +60"]
QUERY_MEANINGS = [
    pytest.param(GET_STATUS, 0, 1, JUMP, id="GET_STATUS"),
    pytest.param(GET_OPENINGS, 0, 1, JUMP, id="GET_OPENINGS"),
    pytest.param(GET_PAIRED_DEVICES, 1, 1, JUMP, id="GET_PAIRED_DEVICES"),
    # Merged, but an opener without a battery may never answer it, so it is no sync probe
    pytest.param(GET_BATTERY, 5, 1, [], id="GET_BATTERY"),
    pytest.param(CLEAR_PAIRED_DEVICES, 0, 2, [], id="CLEAR_PAIRED_DEVICES"),
    pytest.param(TTC_SET_LIMIT, 0, 2, [], id="TTC_SET_LIMIT"),
    # Merged, but an opener without TTC never answers it, so it is no sync probe
    pytest.param(TTC_GET_STATE, 1, 1, [], id="TTC_GET_STATE"),
    pytest.param(LIGHT, TOGGLE, 2, [], id="LIGHT_TOGGLE"),
]
QUERY_MEANING_ARGS = ("type_", "nibble", "copies", "jump")


@pytest.mark.parametrize(QUERY_MEANING_ARGS, QUERY_MEANINGS)
def test_repeat_merges_only_for_queries(
    q: Queue, type_: int, nibble: int, copies: int, jump: list[str]
) -> None:
    q.add(type_, nibble)
    q.add(type_, nibble)
    assert len(q.contents()) == copies


@pytest.mark.parametrize(QUERY_MEANING_ARGS, QUERY_MEANINGS)
def test_only_an_unanswered_sync_probe_moves_the_code_on(
    sp2: Door, type_: int, nibble: int, copies: int, jump: list[str]
) -> None:
    """Only a sync query left unanswered says the opener may be ignoring our code."""
    sp2.sync_start().sp2_command(type_, nibble).wait(1500)
    m = sp2.mark()
    sp2.sync_pass()
    assert sp2.log_texts("rolling code", m) == jump


def test_query_after_a_clear_is_kept(q: Queue) -> None:
    q.add(GET_PAIRED_DEVICES, 1)
    q.add(CLEAR_PAIRED_DEVICES, 0)
    q.add(GET_PAIRED_DEVICES, 1)
    assert len(q.contents()) == 3


def test_full_queue_drops_the_new_command(q: Queue) -> None:
    size = q.sp2.queue_size
    m = q.sp2.mark()
    q.ttc(range(size + 1))
    assert q.sp2.log_texts("Queue full", m) == ["W Queue full, dropping TTC_SET_LIMIT"]
    assert len(q.contents()) == size
    assert q.contents()[-1] == f"TTC_SET_LIMIT nibble=0 byte1=0 byte2={size - 1}"
    assert q.add(LIGHT, ON) == NO_DOOR_ACTION


def test_door_command_fits_a_full_queue(q: Queue) -> None:
    """The door command has its own slot: a Stop always fits."""
    size = q.sp2.queue_size
    q.ttc(range(size))
    m = q.sp2.mark()
    assert q.door(STOP) == NO_DOOR_ACTION
    assert q.sp2.log_texts("Queue full", m) == []
    assert q.contents()[0] == press_packet(STOP)
    assert len(q.contents()) == size + 1


def test_cancel_door_leaves_the_rest(q: Queue) -> None:
    q.door(OPEN)
    q.add(LIGHT, ON)
    assert q.call("cancel_door") == OPEN
    assert q.call("cancel_door") == NO_DOOR_ACTION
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


def test_ttc_answer_replaces_a_queued_one(q: Queue) -> None:
    """ratgdo's TTC_STATE answer is absolute: a newer one replaces the one still queued."""
    q.add(TTC_STATE, 1, 1)
    q.add(GET_STATUS)
    m = q.sp2.mark()
    q.add(TTC_STATE, 1, 1)
    q.sp2._collect()  # noqa: SLF001
    assert q.contents() == [STATUS_QUERY_PACKET, "TTC_STATE nibble=1 byte1=1 byte2=0"]
    assert q.sp2.log_texts("Removing queued", m) == ["D Removing queued TTC_STATE"]
