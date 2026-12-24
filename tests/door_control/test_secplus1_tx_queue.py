"""Security+ 1.0's transmit queue when commands come faster than the bus takes them: every press that goes out
has its release, and the commands last given still go out."""

from __future__ import annotations

from .door import DOOR_PRESS, DOOR_RELEASE, LIGHT_PRESS, LIGHT_RELEASE, Door

LOCK_PRESS, LOCK_RELEASE, QUERY_DOOR_STATUS = 0x34, 0x35, 0x38
FULL = "Queue full"
# A door press called off before it went out leaves its status query in the queue. Of its 16 places the queries
# leave 7 for the presses and releases of all three buttons, and the press queued ahead of each takes one
MOST_QUERIES = 8


def called_off(door: Door, times: int) -> Door:
    """A toggle and a second one that calls it off, that many times on a busy bus."""
    for _ in range(times):
        door.toggle().toggle().run(1, busy=True)
    return door


def sent(door: Door, mark: int) -> list[int]:
    return [int(byte, 16) for byte in door.sent(mark)]


def buttons(door: Door, mark: int) -> list[int]:
    return [byte for byte in sent(door, mark) if byte != QUERY_DOOR_STATUS]


def test_every_button_still_works_with_the_queue_full(sp1: Door) -> None:
    called_off(sp1.opener("CLOSED"), 30)
    mark = sp1.mark()
    sp1.toggle().light("TOGGLE").toggle_lock().run(20, busy=True).run(20_000)
    assert sorted(buttons(sp1, mark)) == sorted(
        [DOOR_PRESS, DOOR_RELEASE]
        + [LIGHT_PRESS, LIGHT_RELEASE, LIGHT_RELEASE]
        + [LOCK_PRESS, LOCK_RELEASE]
    ), sp1.trace(mark)


def test_presses_called_off_leave_no_more_queries_than_fit(sp1: Door) -> None:
    called_off(sp1.opener("CLOSED"), MOST_QUERIES)
    assert not sp1.logs(FULL)
    called_off(sp1, 1)
    assert [e.text for e in sp1.logs(FULL)] == [
        "W Queue full, dropping QUERY_DOOR_STATUS"
    ]
    mark = sp1.mark()
    sp1.run(20_000)
    assert sent(sp1, mark) == [QUERY_DOOR_STATUS] * MOST_QUERIES


def test_the_queue_has_room_again_once_the_bus_is_free(sp1: Door) -> None:
    called_off(sp1.opener("CLOSED"), 30).run(20_000)
    mark = sp1.mark()
    sp1.toggle().run(5000)
    assert sent(sp1, mark) == [DOOR_PRESS, DOOR_RELEASE, QUERY_DOOR_STATUS]
    assert not sp1.logs(FULL, mark)


def test_bytes_due_together_go_out_in_the_order_given(sp1: Door) -> None:
    sp1.opener("CLOSED")
    mark = sp1.mark()
    sp1.toggle_lock().toggle().light("TOGGLE").run(400)
    assert sent(sp1, mark) == [LOCK_PRESS, DOOR_PRESS]
