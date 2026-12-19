"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door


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


def test_door_command_while_a_press_waits_replaces_it(sp2: Door) -> None:
    """A door command sent while an earlier press waits on a busy line replaces it."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.stop().toggle()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.actions(m) == ["STOP", "TOGGLE"]
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=2 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=2 byte1=0 byte2=1 code=0",
    ]
    # The replaced STOP used no rolling code: the next command gets the following one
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


# CommandType values (secplus2_door.h) for commands the Door helpers do not name
GET_OPENINGS = 0x48B
GET_PAIRED_DEVICES = 0x307
SET_TTC = 0x402


def test_commands_on_a_busy_line_all_go_out_in_order(sp2: Door) -> None:
    """Commands sent while a packet waits are queued, not dropped, and take consecutive codes."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.light().lock().query_status().sp2_command(GET_OPENINGS)
    assert sp2.transmits(m) == []
    sp2.line_busy(False).transmit()
    assert sp2.transmits(m) == [
        "LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "LOCK nibble=1 byte1=0 byte2=0 code=1",
        "GET_STATUS nibble=0 byte1=0 byte2=0 code=2",
        "GET_OPENINGS nibble=0 byte1=0 byte2=0 code=3",
    ]


def test_release_is_timed_from_a_queued_press(sp2: Door) -> None:
    """A press queued behind other packets schedules its release when the press goes out."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    sp2.light().open().wait(500)
    sp2.line_busy(False).transmit().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1500 LIGHT nibble=1 byte1=0 byte2=0 code=0",
        "1500 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=1",
        "1650 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=1",
    ]


def test_two_commands_between_press_and_release_follow_the_release(sp2: Door) -> None:
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(20).light().wait(20).query_status().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=1",
        "GET_STATUS nibble=0 byte1=0 byte2=0 code=2",
    ]
    press, release = sp2.since(m, "tx")[:2]
    assert release.t - press.t == 150


def test_release_on_a_busy_line_still_goes_out_first(sp2: Door) -> None:
    """A collision on the release keeps it at the head: the command queued behind it waits."""
    sp2.sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(50).line_busy().light().wait(300)
    assert sp2.transmits(m) == ["DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0"]
    sp2.line_busy(False).transmit()
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "LIGHT nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_full_queue_logs_and_drops(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    for seconds in range(11):
        sp2.sp2_command(SET_TTC, 0, 0, seconds)
    assert [e.text for e in sp2.logs("queue full", m)] == [
        "W Command queue full, dropping command: SET_TTC"
    ]
    sp2.line_busy(False).transmit()
    assert sp2.transmits(m) == [
        f"SET_TTC nibble=0 byte1=0 byte2={seconds} code={seconds}"
        for seconds in range(10)
    ]


def test_queued_close_replaces_a_queued_open(sp2: Door) -> None:
    """A door command not yet sent is dropped for a newer one: the stale move never runs."""
    sp2.obstruction_sensor()  # an opener with sensors takes CLOSE
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().close()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=0 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=0 byte1=0 byte2=1 code=0",
    ]


def test_queued_stop_replaces_a_queued_move(sp2: Door) -> None:
    sp2.sp2_status("STOPPED").line_busy()
    m = sp2.mark()
    sp2.open().sp2_status("OPENING").stop()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
    ]


def test_newer_light_and_lock_commands_replace_queued_ones(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    sp2.light(True).lock(True).light(False).lock(False)
    sp2.line_busy(False).transmit()
    assert sp2.transmits(m) == [
        "LIGHT nibble=0 byte1=0 byte2=0 code=0",
        "LOCK nibble=0 byte1=0 byte2=0 code=1",
    ]


def test_repeated_queries_are_coalesced(sp2: Door) -> None:
    sp2.line_busy()
    m = sp2.mark()
    sp2.query_status().sp2_command(GET_OPENINGS).light()
    sp2.query_status().sp2_command(GET_OPENINGS).query_status()
    sp2.sp2_command(GET_PAIRED_DEVICES, 1).sp2_command(GET_PAIRED_DEVICES, 2)
    sp2.sp2_command(GET_PAIRED_DEVICES, 1)
    sp2.line_busy(False).transmit()
    assert [t.rsplit(" ", 1)[0] for t in sp2.transmits(m)] == [
        "GET_STATUS nibble=0 byte1=0 byte2=0",
        "GET_OPENINGS nibble=0 byte1=0 byte2=0",
        "LIGHT nibble=1 byte1=0 byte2=0",
        "GET_PAIRED_DEVICES nibble=1 byte1=0 byte2=0",
        "GET_PAIRED_DEVICES nibble=2 byte1=0 byte2=0",
    ]


def test_door_command_between_press_and_release_follows_the_release(sp2: Door) -> None:
    """A press already sent keeps its release: a newer door command goes out after it."""
    sp2.sp2_status("STOPPED")
    m = sp2.mark()
    sp2.open().wait(50).sp2_status("OPENING").stop().wait(1000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=3 byte1=1 byte2=1 code=1",
        "1300 DOOR_ACTION nibble=3 byte1=0 byte2=1 code=1",
    ]
