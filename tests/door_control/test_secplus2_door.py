"""Security+ 2.0 packets with the real Secplus2Door: a door command is a press packet, then a
release packet 150 ms after the press went out, and a STATUS packet carries the door, light, lock,
obstruction and learn states. Records main's behaviour; test_secplus.py covers DoorControl on top."""

from __future__ import annotations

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
DISABLED = 0x09
HOLDING = 0x0A
READY = 0x0C
INITIALIZING = 0x0D
TOGGLE = "TTC_ACTION nibble=1 byte1=4 byte2=0"
QUERY = "TTC_GET_STATE nibble=1 byte1=0 byte2=0"


def packets(door: Door, mark: int) -> list[str]:
    """Packets sent since `mark`, as "<ms> <packet>" without the rolling code."""
    return [f"{e.t} {e.text.rsplit(' ', 1)[0]}" for e in door.since(mark, "tx")]


def hold(door: Door, on: bool, reply: int) -> Door:
    """A switch request, answered at once by a TTC_STATE."""
    return door.ttc_hold(on).ttc_state(reply)


def test_ttc_state_packet_sets_the_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(COUNTING).ttc_state(0x01)  # 0x01 is a wall control's ack, not a state
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_COUNTING"]
    assert sp2.since(m, "log") == []


def test_undecoded_ttc_state_is_logged(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(0x05)
    assert [e.text for e in sp2.since(m, "log")] == ["D Unknown TTC state 0x05"]


@pytest.mark.parametrize(
    ("state", "on"), [(READY, True), (COUNTING, True), (HOLDING, False)]
)
def test_hold_request_asks_then_toggles(sp2: Door, state: int, on: bool) -> None:
    """The reply differs from the request: one toggle. The switch only follows reports."""
    sp2.ttc_state(state)
    m = sp2.mark()
    hold(sp2, on, state).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]
    assert sp2.since(m, "publish") == []


@pytest.mark.parametrize(
    ("state", "on"), [(HOLDING, True), (READY, False), (COUNTING, False)]
)
def test_hold_request_that_matches_sends_no_toggle(
    sp2: Door, state: int, on: bool
) -> None:
    """The reply shows the request already: no toggle, and the switch gets the state again."""
    sp2.ttc_state(state)
    m = sp2.mark()
    hold(sp2, on, state).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}"]
    assert len(sp2.since(m, "publish")) == 1


def test_hold_decided_on_the_reply_not_the_last_report(sp2: Door) -> None:
    """The last report is stale both ways: a HOLD at the wall control not yet broadcast makes
    hold on send nothing, and a REL not yet broadcast makes it toggle."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, HOLDING)
    assert packets(sp2, m) == [f"1000 {QUERY}"]
    m = sp2.mark()
    hold(sp2, True, COUNTING)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]


@pytest.mark.parametrize("reply", [DISABLED, INITIALIZING])
def test_hold_reply_with_ttc_not_enabled_sends_no_toggle(sp2: Door, reply: int) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, reply)
    assert packets(sp2, m) == [f"1000 {QUERY}"]


def test_hold_reply_decides_once(sp2: Door) -> None:
    """After the reply the request is forgotten: later reports send nothing."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1000).ttc_state(COUNTING).wait(25000).ttc_state(
        COUNTING
    )
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]


def test_newer_hold_request_replaces_the_last(sp2: Door) -> None:
    """On, then off before the reply: the reply is checked against off."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).ttc_hold(False).ttc_state(COUNTING)
    assert TOGGLE not in " ".join(packets(sp2, m))


@pytest.mark.parametrize("state", [None, DISABLED, INITIALIZING])
def test_hold_refused_until_ttc_is_enabled(sp2: Door, state: int | None) -> None:
    """Unknown (no TTC, or not reported yet), disabled or initializing: send nothing, warn
    and publish the real state again so the switch snaps back."""
    if state is not None:
        sp2.ttc_state(state)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert sp2.transmits(m) == []
    assert len(sp2.since(m, "publish")) == 1
    assert sp2.logs("W TTC hold not sent: TTC state is", m)


def test_hold_query_dropped_on_a_busy_line(sp2: Door) -> None:
    """Another packet waits for the line, so the query is dropped: log it, put the switch back,
    and a report read later decides nothing."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING).line_busy()
    sp2.open()
    m = sp2.mark()
    sp2.ttc_hold(True)
    assert sp2.logs("D TTC state query not sent: the line is busy", m)
    assert len(sp2.since(m, "publish")) == 1
    sp2.ttc_state(COUNTING).line_busy(False).transmit().wait(60000)
    assert [p for p in packets(sp2, m) if " TTC_" in p] == []


def test_ttc_state_query_on_the_first_sync_pass_only(sp2: Door) -> None:
    """Asked once while unknown; not every opener has TTC, so it is not retried."""
    m = sp2.mark()
    sp2.sync_ttc_state(0).wait(2000).sync_ttc_state(1).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}"]
    m = sp2.mark()
    sp2.ttc_state(COUNTING).sync_ttc_state(0)
    assert packets(sp2, m) == []


def test_hold_query_waits_for_the_door_release(sp2: Door) -> None:
    """A door press does not advance the rolling code and its release reuses it 150 ms later;
    a TTC packet due in that gap waits, so the release still pairs with the press."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.open().wait(50).ttc_hold(True).wait(200)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1150 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_hold_toggle_waits_for_the_door_release(sp2: Door) -> None:
    """The reply arrives between a door press and its release: the toggle waits too."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).open().wait(50).ttc_state(COUNTING).wait(200)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")] == [
        "1000 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=0",
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=1",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=1",
        "1150 TTC_ACTION nibble=1 byte1=4 byte2=0 code=2",
    ]
