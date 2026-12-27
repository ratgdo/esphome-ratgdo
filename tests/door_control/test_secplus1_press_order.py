"""Security+ 1.0 press and release order on the bus. Every press ratgdo sends needs its release
before the next press, or the opener reads press, press, release as one long press and the second
command is lost.

Secplus1Transmit keeps the bytes to send in pending_tx_, a queue ordered by due time
(TxQueue), and loop() sends the earliest due byte more than 200 ms after the last one. A press
is queued due now; its release is queued when the press goes out (enqueue_command_pair_()), due
500 ms later for the door and 3500 ms later for the lock. The status query that follows a door press
is queued with its release, due 600 ms after the press. A press due before the last one's release
waits for it (settle_front_()). run() drives that real queue and loop().
"""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door
from .test_secplus1 import _emulated_panel

DOOR_PRESS = "30"
DOOR_RELEASE = "31"
LIGHT_PRESS = "32"
LOCK_PRESS = "34"
LOCK_RELEASE = "35"
QUERY_DOOR_STATUS = "38"


def _sent(sp1: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """Each byte written to the bus since mark, with when it went out, from start."""
    return [(e.t - start, e.text) for e in sp1.since(mark, "sent")]


def _presses(sp1: Door, mark: int) -> list[str]:
    """The press and release bytes written since mark, without the status queries."""
    return [b for b in sp1.sent(mark) if b != QUERY_DOOR_STATUS]


def test_door_toggle_is_press_release_then_status_query(sp1: Door) -> None:
    """A single toggle: the press at once, its release 500 ms later, and the status query,
    due 600 ms after the press, once more than 200 ms have passed after the release."""
    sp1.opener("CLOSED")
    start = sp1.now
    m = sp1.mark()
    sp1.toggle().run(3000)
    assert _sent(sp1, m, start) == [
        (0, DOOR_PRESS),
        (500, DOOR_RELEASE),
        (701, QUERY_DOOR_STATUS),
    ], sp1.trace(m)


def test_the_status_is_asked_for_after_the_release_of_a_held_up_press(
    sp1: Door,
) -> None:
    sp1.opener("CLOSED").toggle().run(3000, busy=True)
    m = sp1.mark()
    sp1.run(3000)
    assert sp1.sent(m) == [DOOR_PRESS, DOOR_RELEASE, QUERY_DOOR_STATUS], sp1.trace(m)


def test_the_status_asked_for_before_a_second_press_waits_for_the_first_release(
    sp1: Door,
) -> None:
    """A Stop just as the door reaches the top sends it down, and is pressed again. The clock ticks
    while the first press goes out: the status, asked for as the press is released, comes after it."""
    sp1.opener("OPENING").stop()
    m = sp1.mark()
    sp1.run_ticking().run(100).opener("OPEN").opener("CLOSING").run(3000)
    assert sp1.sent(m)[:4] == [
        DOOR_PRESS,
        DOOR_RELEASE,
        QUERY_DOOR_STATUS,
        DOOR_PRESS,
    ], sp1.trace(m)


def test_lock_toggle_is_press_then_release(sp1: Door) -> None:
    """A lock toggle: the press at once, its release 3.5 s later."""
    sp1.other_status()
    start = sp1.now
    m = sp1.mark()
    sp1.toggle_lock().run(5000)
    assert _sent(sp1, m, start) == [(0, LOCK_PRESS), (3500, LOCK_RELEASE)], sp1.trace(m)


@pytest.mark.parametrize("second_after", [100, 300])
def test_second_door_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second toggle while the first press's release waits must go out after that release."""
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.toggle().run(second_after).toggle().run(5000)
    assert _presses(sp1, m) == [
        DOOR_PRESS,
        DOOR_RELEASE,
        DOOR_PRESS,
        DOOR_RELEASE,
    ], sp1.trace(m)


@pytest.mark.parametrize("second_after", [100, 300])
def test_second_lock_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """A second lock toggle while the first press's release waits must go out after that
    release."""
    sp1.other_status()
    m = sp1.mark()
    sp1.toggle_lock().run(second_after).toggle_lock().run(10000)
    assert _presses(sp1, m) == [
        LOCK_PRESS,
        LOCK_RELEASE,
        LOCK_PRESS,
        LOCK_RELEASE,
    ], sp1.trace(m)


def test_second_door_toggle_goes_out_next_after_the_first_release(sp1: Door) -> None:
    """Ahead of the first press's status query, and more than 200 ms after the release as any byte. Its own
    query does not hold up its release."""
    sp1.opener("CLOSED")
    start = sp1.now
    m = sp1.mark()
    sp1.toggle().run(100).toggle().run(3000)
    assert _sent(sp1, m, start) == [
        (0, DOOR_PRESS),
        (500, DOOR_RELEASE),
        (701, DOOR_PRESS),
        (902, QUERY_DOOR_STATUS),
        (1201, DOOR_RELEASE),
        (1402, QUERY_DOOR_STATUS),
    ], sp1.trace(m)


def test_third_door_toggle_calls_off_the_waiting_second(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.toggle().run(100).toggle().run(100).toggle().run(5000)
    assert _presses(sp1, m) == [DOOR_PRESS, DOOR_RELEASE], sp1.trace(m)


def test_two_unsent_door_toggles_cancel(sp1: Door) -> None:
    """A busy bus holds the first one until the second."""
    sp1.opener("OPEN")
    m = sp1.mark()
    sp1.toggle().run(100, busy=True).toggle().run(5000)
    assert sp1.sent(m) == [], sp1.trace(m)


@pytest.mark.parametrize(
    ("state", "press"),
    [("CLOSED", Door.stop), ("OPEN", Door.open), ("CLOSED", Door.close)],
)
def test_command_the_door_already_meets_calls_off_an_unsent_toggle(
    sp1: Door, state: str, press: Callable[[Door], Door]
) -> None:
    sp1.opener(state)
    m = sp1.mark()
    press(sp1.toggle().run(100, busy=True)).run(5000)
    assert _presses(sp1, m) == [], sp1.trace(m)


@pytest.mark.parametrize(
    ("state", "first", "last"),
    [("OPEN", Door.close, Door.open), ("CLOSED", Door.open, Door.close)],
    ids=["close-open", "open-close"],
)
def test_command_the_door_already_meets_calls_off_the_opposite_one(
    sp1: Door, state: str, first: Callable[[Door], Door], last: Callable[[Door], Door]
) -> None:
    sp1.opener(state)
    m = sp1.mark()
    last(first(sp1).run(100, busy=True)).run(5000)
    assert _presses(sp1, m) == [], sp1.trace(m)


def test_open_calls_off_a_close_waiting_for_a_release(sp1: Door) -> None:
    """The Toggle is out; the Close behind it waits, and the door still reads OPEN."""
    sp1.opener("OPEN")
    m = sp1.mark()
    sp1.toggle().run(100).close().run(100).open().run(5000)
    assert _presses(sp1, m) == [DOOR_PRESS, DOOR_RELEASE], sp1.trace(m)


def test_open_after_an_unsent_toggle_opens_the_door(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.toggle().run(100, busy=True).open().run(5000)
    assert _presses(sp1, m) == [DOOR_PRESS, DOOR_RELEASE], sp1.trace(m)


@pytest.mark.parametrize(
    ("press", "sent"),
    [
        (Door.toggle, [DOOR_PRESS, DOOR_RELEASE]),
        (Door.toggle_lock, [LOCK_PRESS, LOCK_RELEASE]),
    ],
    ids=["door", "lock"],
)
def test_emulated_panel_second_press_waits_for_the_first_release(
    sp1: Door, press: Callable[[Door], Door], sent: list[str]
) -> None:
    """Emulating the wall panel, queued bytes go out only in the slots of its timer."""
    _emulated_panel(sp1).opener("CLOSED")
    m = sp1.mark()
    press(sp1).run(300)
    press(sp1).run(10000)
    assert [b for b in sp1.sent(m) if b in sent] == sent * 2, sp1.trace(m)


def test_closed_report_before_the_press_takes_effect_keeps_fast_polling(
    sp1: Door,
) -> None:
    """Behind a 0x37 panel a CLOSED report from before the press takes effect must not end the fast
    polling, which brings in what it did."""
    sp1.panel_0x37().status(0x05)
    m = sp1.mark()
    sp1.toggle().run(100)
    assert sp1.presses(m) == 1, sp1.trace(m)
    sp1.status(0x05)
    assert sp1.door_moving


def test_report_that_calls_off_the_waiting_press_ends_fast_polling(sp1: Door) -> None:
    """Behind a 0x37 panel one report both changes and confirms the state. The door went down for an
    Open, and is stopped from the wall while the press to correct it waits: that press is called off
    before the report is taken as confirmed, so the door reads at rest."""
    sp1.panel_0x37().status(0x04).status(0x00).open().run(100)
    m = sp1.mark()
    assert sp1.status(0x04).toggles(m) == 1, sp1.trace(m)
    sp1.status(0x00)
    assert not sp1.door_moving, sp1.trace(m)
    assert sp1.run(5000).presses(m) == 0, sp1.trace(m)


def test_a_waiting_lock_press_does_not_hold_a_door_press(sp1: Door) -> None:
    sp1.other_status()
    m = sp1.mark()
    sp1.toggle_lock().run(100).toggle_lock().run(300).toggle().run(1000)
    assert _presses(sp1, m) == [LOCK_PRESS, DOOR_PRESS, DOOR_RELEASE], sp1.trace(m)


# A 0x37 wall panel polls the opener about every 250 ms
PANEL_POLL = 250


def _panel_polls(sp1: Door, ms: int) -> Door:
    """ms of Secplus1::loop() with a 0x37 query read from the panel every PANEL_POLL ms."""
    for _ in range(ms // PANEL_POLL):
        sp1.run(PANEL_POLL).rx(0x37)
    return sp1


def test_0x37_panel_back_after_a_minute_gets_the_status_within_10_s(sp1: Door) -> None:
    """The time of the last status query is kept in 16 bits. After a silence of just over 65 s it
    looks new, and the next query still goes out 10 s later at the latest."""
    sp1.panel_0x37().status(0x05)
    _panel_polls(sp1, 11000)
    m = sp1.mark()
    sp1.run(2**16)
    assert sp1.sent(m) == [], sp1.trace(m)
    _panel_polls(sp1, 10500)
    assert sp1.sent(m) == [QUERY_DOOR_STATUS], sp1.trace(m)


@pytest.mark.parametrize("second_after", [100, 300])
def test_0x37_panel_second_lock_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """Behind a 0x37 panel a lock press goes out only in answer to the panel's 0x37 query
    (handle_command_()), not from loop(); the second press must still wait for the first
    release."""
    sp1.panel_0x37().other_status()
    m = sp1.mark()
    sp1.toggle_lock().rx(0x37).run(second_after).toggle_lock()
    _panel_polls(sp1, 10000)
    assert _presses(sp1, m) == [
        LOCK_PRESS,
        LOCK_RELEASE,
        LOCK_PRESS,
        LOCK_RELEASE,
    ], sp1.trace(m)


@pytest.mark.parametrize("second_after", [100, 300])
def test_0x37_panel_second_door_toggle_waits_for_the_first_release(
    sp1: Door, second_after: int
) -> None:
    """Behind a 0x37 panel door presses go out from loop() between the panel's queries, and
    each query while the door moves injects a status query; the second press must still wait
    for the first release."""
    sp1.panel_0x37().status(0x05)
    m = sp1.mark()
    sp1.toggle().run(second_after).toggle()
    _panel_polls(sp1, 5000)
    assert _presses(sp1, m) == [
        DOOR_PRESS,
        DOOR_RELEASE,
        DOOR_PRESS,
        DOOR_RELEASE,
    ], sp1.trace(m)
