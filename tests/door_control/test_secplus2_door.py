"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top.
Tests marked known_bug are cases main gets wrong, written as the behaviour wanted."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door, known_bug


def test_status_packet_sets_every_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("CLOSED", light=True, lock=True, learn=True)
    assert sp2.states(m) == ["CLOSED"]
    assert [e.text for e in sp2.since(m, "received")] == [
        "light ON",
        "lock LOCKED",
        "obstruction CLEAR",
        "learn ACTIVE",
    ]


def test_status_packet_obstruction(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sp2_status("OPEN", obstructed=True)
    assert "obstruction OBSTRUCTED" in [e.text for e in sp2.since(m, "received")]


def test_door_command_is_press_then_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
    ]


def test_release_follows_the_press_once_it_is_sent(sp2: Door) -> None:
    """On a busy line the press waits; the release is timed from when the press went out."""
    sp2.sp2_status("OPEN").line_busy()
    m = sp2.mark()
    sp2.close().wait(500)
    assert sp2.transmits(m) == []
    sp2.line_busy(False).transmit().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1500 DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "1650 DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]


@known_bug("send_command() drops a door command while another packet waits")
def test_toggle_while_a_stop_waits_replaces_it(sp2: Door) -> None:
    """A toggle sent while a STOP waits on a busy line takes its place: the last press wins."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.stop().toggle()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]
    m = sp2.mark()
    sp2.sp2_status("STOPPED").open().wait(1000)
    assert [t.split(" ")[-1] for t in sp2.transmits(m)] == ["code=1", "code=1"]


def test_press_and_release_share_a_rolling_code(sp2: Door) -> None:
    """The press does not advance the rolling code; the release does, for the next command."""
    m = sp2.mark()
    sp2.sp2_status("CLOSED").open().wait(1000)
    sp2.sp2_status("OPEN").obstruction_sensor().close().wait(1000)
    sp2.sp2_status("CLOSING").stop().wait(1000)
    assert [t.split(" ")[-1] for t in sp2.transmits(m)] == [
        "code=0",
        "code=0",
        "code=1",
        "code=1",
        "code=2",
        "code=2",
    ]


@known_bug(
    "a command sent between a door press and its release advances the rolling code, "
    "so the release no longer matches the press"
)
@pytest.mark.parametrize(
    ("send", "packet"),
    [
        (Door.light, "LIGHT nibble=1 byte1=0 byte2=0"),
        (Door.lock, "LOCK nibble=1 byte1=0 byte2=0"),
        (Door.query_status, "GET_STATUS nibble=0 byte1=0 byte2=0"),
    ],
    ids=["light", "lock", "status_query"],
)
def test_command_between_press_and_release_waits_for_the_release(
    sp2: Door, send: Callable[[Door], Door], packet: str
) -> None:
    """A light, lock or status packet sent in the 150 ms before a release goes out after it, so
    the press and release still share a rolling code."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    send(sp2.open().wait(50))
    sp2.wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        f"{packet} code=1",
    ]
    press, release = sp2.since(m, "tx")[:2]
    assert release.t - press.t == 150  # the release keeps its timing


def test_close_while_opening_sends_stop_then_close(sp2: Door) -> None:
    sp2.obstruction_sensor()  # an opener with sensors takes CLOSE
    sp2.sp2_status("OPENING")
    m = sp2.mark()
    sp2.close().wait(300).sp2_status("STOPPED").wait(500)
    assert [t.split(" ")[1] for t in sp2.transmits(m)] == [
        "nibble=3",
        "nibble=3",
        "nibble=0",
        "nibble=0",
    ]


def test_status_packet_clear_bits(sp2: Door) -> None:
    """#149, #132: the learn (byte2 bit 5), light (bit 1) and lock (bit 0) bits clear report
    INACTIVE, OFF and UNLOCKED, not UNKNOWN."""
    m = sp2.mark()
    sp2.sp2_status("OPEN")
    assert [e.text for e in sp2.since(m, "received")] == [
        "light OFF",
        "lock UNLOCKED",
        "obstruction CLEAR",
        "learn INACTIVE",
    ]


@known_bug("send_command() drops a packet sent while another one waits")
def test_commands_on_a_busy_line_all_go_out_in_order(sp2: Door) -> None:
    """A light and a lock sent while the line is busy both go out, with consecutive codes."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light().lock()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=1",
    ]


@known_bug("send_command() sends a packet as soon as the last one went out")
def test_commands_sent_together_go_out_150_ms_apart(sp2: Door) -> None:
    m = sp2.mark()
    sp2.light().lock().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1150 LOCK nibble=1 byte1=0 byte2=0 code=1",
    ]


@known_bug("a door command sent while a light packet waits is dropped")
def test_open_while_a_light_waits_goes_out(sp2: Door) -> None:
    """The door press goes out first, its release 150 ms later, then the light."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light().open()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


@known_bug(
    "a Stop sent while a light packet waits is dropped, so the door keeps moving"
)
def test_stop_while_a_light_waits_goes_out(sp2: Door) -> None:
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.light().stop()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


@known_bug(
    "a Stop right after an Open logs that the door is not moving and sends nothing"
)
def test_stop_right_after_an_open_stops_the_door_after_its_release(sp2: Door) -> None:
    """The door still reads CLOSED, but the Open went out: the Stop is a STOP."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).stop().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]
    assert sp2.logs("not moving", m) == []


@known_bug(
    "a Stop before the opener reports OPENING is dropped, and the door opens fully"
)
def test_stop_before_the_opener_reports_opening_stops_the_door(sp2: Door) -> None:
    """Open from CLOSED, then Stop 1 s later while the opener has not reported the move yet."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(1000).stop().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "2000 DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "2150 DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]
    assert sp2.logs("not moving", m) == []
