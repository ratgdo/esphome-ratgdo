"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top."""

from __future__ import annotations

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


def test_command_while_a_packet_waits_is_dropped(sp2: Door) -> None:
    """send_command() drops a door command while another packet is pending, without its release."""
    sp2.sp2_status("OPENING").line_busy()
    m = sp2.mark()
    sp2.stop().toggle()
    sp2.line_busy(False).transmit().wait(1000)
    assert sp2.actions(m) == ["STOP", "TOGGLE"]
    assert sp2.transmits(m) == [
        "DOOR_ACTION nibble=3 byte1=1 byte2=1 code=0",
        "DOOR_ACTION nibble=3 byte1=0 byte2=1 code=0",
    ]
    # The dropped TOGGLE used no rolling code: the next command gets the following one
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


COUNTING = 0x02
HOLDING = 0x0A


def test_ttc_state_packet_sets_the_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(COUNTING).ttc_state(0x01)  # 0x01 is a wall control's ack, not a state
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_COUNTING"]


def test_ttc_toggle_refused_until_the_opener_reports_ttc(sp2: Door) -> None:
    """Openers without TTC, or before their state is known, get no TTC_ACTION."""
    m = sp2.mark()
    sp2.ttc_toggle().wait(60000)
    sp2.ttc_state(0x09).ttc_toggle().wait(60000)  # disabled
    assert sp2.transmits(m) == []


def test_ttc_toggle_sends_the_wall_control_packet(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_toggle()
    assert sp2.transmits(m) == ["TTC_ACTION nibble=1 byte1=4 byte2=0 code=0"]
    # The state only changes when the opener reports it
    assert sp2.since(m, "received") == []
    sp2.wait(2000).ttc_state(HOLDING).wait(60000)
    assert sp2.transmits(m) == ["TTC_ACTION nibble=1 byte1=4 byte2=0 code=0"]
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_HOLDING"]


def test_ttc_toggle_unreported_is_followed_by_a_state_query(sp2: Door) -> None:
    """When the opener does not report a state after a toggle (a toggle that waited on a busy
    line, or a lost report), ratgdo asks, so the state does not stay stale."""
    sp2.ttc_state(COUNTING).line_busy()
    m = sp2.mark()
    sp2.ttc_toggle().wait(500).line_busy(False).transmit().wait(30000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1500 TTC_ACTION nibble=1 byte1=4 byte2=0 code=0",
        "31000 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=1",
    ]
    m = sp2.mark()
    sp2.ttc_state(HOLDING).wait(60000)
    assert sp2.transmits(m) == []
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_HOLDING"]


def test_ttc_state_query_retried_when_dropped(sp2: Door) -> None:
    """The sync's query goes again while unanswered, a bounded number of times, without the sync
    waiting for it: an opener without TTC never answers."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.query_ttc_state().line_busy(False).wait(60000)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "6000 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=0",
        "11000 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_ttc_state_query_stops_once_answered(sp2: Door) -> None:
    m = sp2.mark()
    sp2.query_ttc_state().wait(1000).ttc_state(COUNTING).wait(60000)
    assert sp2.transmits(m) == ["TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=0"]
