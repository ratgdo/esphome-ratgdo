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


def ttc_packets(door: Door, mark: int) -> list[str]:
    return [p for p in packets(door, mark) if " TTC_" in p]


def packet_names(packets: list[str]) -> list[str]:
    """`packets` without their times."""
    return [p.split(" ", 1)[1] for p in packets]


def test_ttc_state_packet_sets_the_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(COUNTING).ttc_state(0x01)  # 0x01 is a wall control's ack, not a state
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_COUNTING"]


def hold(door: Door, on: bool, reply: int) -> Door:
    """A switch request, answered at once by a fresh TTC_STATE."""
    return door.ttc_hold(on).ttc_state(reply)


@pytest.mark.parametrize("state", [READY, COUNTING])
def test_hold_on_sends_one_toggle(sp2: Door, state: int) -> None:
    sp2.ttc_state(state)
    m = sp2.mark()
    hold(sp2, True, state)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]
    # The switch only follows what the opener reports
    assert sp2.since(m, "publish") == []


def test_hold_off_while_holding_sends_one_toggle(sp2: Door) -> None:
    sp2.ttc_state(HOLDING)
    m = sp2.mark()
    hold(sp2, False, HOLDING)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]


def test_hold_decided_on_a_fresh_state(sp2: Door) -> None:
    """The cached state is stale (a HOLD at the wall control not broadcast yet): the reply to
    the query shows Holding, so a hold on request sends nothing instead of releasing it."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, HOLDING).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}"]
    assert sp2.since(m, "publish")[-1].text == "ttc TTC_ENABLED_HOLDING"


def test_hold_without_a_state_reply_is_refused(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"6000 {QUERY}", f"11000 {QUERY}"]
    assert sp2.logs("W TTC hold not sent: no TTC state reply", m)
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_COUNTING"]


@pytest.mark.parametrize(
    ("state", "on"), [(HOLDING, True), (READY, False), (COUNTING, False)]
)
def test_hold_request_that_matches_sends_no_toggle(
    sp2: Door, state: int, on: bool
) -> None:
    """The switch seems to show the request already, but the reported state can be stale: ask,
    and send no toggle when the reply matches. The switch gets the state again."""
    sp2.ttc_state(state)
    m = sp2.mark()
    hold(sp2, on, state).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}"]
    assert len(sp2.since(m, "publish")) == 1


def test_hold_released_at_the_wall_is_found_by_the_query(sp2: Door) -> None:
    """Holding is reported, but a REL at the wall control has not been broadcast yet: a hold on
    request asks, sees Counting and sends the toggle."""
    sp2.ttc_state(HOLDING)
    m = sp2.mark()
    hold(sp2, True, COUNTING)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}"]


@pytest.mark.parametrize("state", [None, DISABLED, INITIALIZING])
def test_hold_refused_until_ttc_is_enabled(sp2: Door, state: int | None) -> None:
    """Unknown (no TTC, or not reported yet), disabled or initializing: send nothing, log why and
    publish the real state again so the switch snaps back."""
    if state is not None:
        sp2.ttc_state(state)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert sp2.transmits(m) == []
    assert len(sp2.since(m, "publish")) == 1
    assert sp2.logs("W TTC hold not sent", m)


def test_hold_is_followed_by_a_quick_state_query(sp2: Door) -> None:
    """The opener can take 25 s to report a hold, so ratgdo asks after 1.5 s and stops once
    answered."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1500)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    sp2.wait(500).ttc_state(HOLDING).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_HOLDING"]


def test_ttc_state_query_retried_when_dropped(sp2: Door) -> None:
    """The sync's query goes again while unanswered, three times in all, without the sync
    waiting for it: an opener without TTC never answers."""
    sp2.line_busy()
    m = sp2.mark()
    sp2.sync_ttc_state().line_busy(False).wait(60000)
    assert packets(sp2, m) == [f"6000 {QUERY}", f"11000 {QUERY}"]


def test_ttc_state_query_only_on_the_first_sync_pass(sp2: Door) -> None:
    """Later sync passes leave the retries running instead of starting three more."""
    m = sp2.mark()
    sp2.sync_ttc_state(0).wait(2000).sync_ttc_state(1).wait(3000).sync_ttc_state(
        2
    ).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"6000 {QUERY}", f"11000 {QUERY}"]


def test_ttc_state_query_stops_once_answered(sp2: Door) -> None:
    m = sp2.mark()
    sp2.sync_ttc_state().wait(1000).ttc_state(COUNTING).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}"]


def test_hold_decided_on_a_state_read_after_the_query(sp2: Door) -> None:
    """The query meets another packet on the line and is dropped; a report read once that
    packet goes out is older than the query, so it does not decide the toggle. The retried
    query's reply does."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING).line_busy()
    sp2.open()
    m = sp2.mark()
    sp2.ttc_hold(True).wait(200).ttc_state(COUNTING)
    sp2.line_busy(False).transmit().wait(1000)
    assert ttc_packets(sp2, m) == []
    assert sp2.logs("ignoring command: TTC_GET_STATE", m)  # the dropped query is logged
    sp2.wait(4000).ttc_state(COUNTING)
    assert ttc_packets(sp2, m) == [f"6000 {QUERY}", f"6200 {TOGGLE}"]


def test_hold_confirm_query_counts_from_transmission(sp2: Door) -> None:
    """A toggle held up by a busy line is confirmed 1.5 s after it goes out."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).line_busy().ttc_state(COUNTING)
    sp2.wait(3000).line_busy(False).transmit().wait(1500)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"4000 {TOGGLE}", f"5500 {QUERY}"]


def test_hold_confirm_survives_an_unchanged_report(sp2: Door) -> None:
    """A report of the old state before the release takes effect does not end the
    confirmation; the requested state does."""
    sp2.ttc_state(HOLDING)
    m = sp2.mark()
    hold(sp2, False, HOLDING).wait(200).ttc_state(HOLDING).wait(1300)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    sp2.ttc_state(READY).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    assert not sp2.logs("not confirmed", m)


def test_hold_not_confirmed_is_logged(sp2: Door) -> None:
    """The opener keeps reporting the old state: after the last query, warn with what it
    reports and put the switch back."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1600).ttc_state(COUNTING).wait(60000)
    assert packets(sp2, m) == [
        f"1000 {QUERY}",
        f"1000 {TOGGLE}",
        f"2500 {QUERY}",
        f"7500 {QUERY}",
        f"12500 {QUERY}",
    ]
    assert sp2.logs(
        "TTC hold ON not confirmed: the opener reports TTC_ENABLED_COUNTING", m
    )
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_COUNTING"]


@pytest.mark.parametrize(
    ("start", "needle"),
    [
        ("sync", "TTC state queries at sync went unanswered"),
        ("toggle", "TTC state queries after a hold toggle went unanswered"),
    ],
)
def test_unanswered_ttc_queries_are_logged_once(
    sp2: Door, start: str, needle: str
) -> None:
    if start == "sync":
        m = sp2.mark()
        sp2.sync_ttc_state()
    else:
        sp2.ttc_state(COUNTING)
        m = sp2.mark()
        hold(sp2, True, COUNTING)
    sp2.wait(60000)
    assert len(sp2.logs("went unanswered", m)) == 1
    assert sp2.logs(needle, m)


def test_undecoded_ttc_state_is_logged(sp2: Door) -> None:
    """A wall control's 0x01 ack is dropped silently; any other unknown byte1 is logged."""
    m = sp2.mark()
    sp2.ttc_state(0x01).ttc_state(0x05)
    assert [e.text for e in sp2.since(m, "log")] == ["D Unknown TTC state 0x05"]


@pytest.mark.parametrize("second", [True, False])
def test_one_hold_request_at_a_time(sp2: Door, second: bool) -> None:
    """A second request before the first is confirmed is refused: from Counting two toggles
    would set and release the hold, and a reversal would race the first."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(200).ttc_hold(second)
    assert sp2.logs("W TTC hold not sent: the last request is not finished", m)
    assert len(sp2.since(m, "publish")) == 1
    sp2.wait(1300).ttc_state(HOLDING).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    # Confirmed: the next request goes
    m = sp2.mark()
    hold(sp2, False, HOLDING)
    assert packet_names(packets(sp2, m)) == [QUERY, TOGGLE]


def test_queued_toggle_keeps_the_request_until_confirmed(sp2: Door) -> None:
    """The toggle itself meets a busy line: requests stay refused while it waits, then it goes
    out, the state confirms it and the next request is accepted."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).line_busy().ttc_state(COUNTING).wait(10000).ttc_hold(False)
    assert sp2.logs("W TTC hold not sent: the last request is not finished", m)
    sp2.line_busy(False).transmit().wait(1500).ttc_state(HOLDING)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"11000 {TOGGLE}", f"12500 {QUERY}"]
    m = sp2.mark()
    hold(sp2, False, HOLDING)
    assert packet_names(packets(sp2, m)) == [QUERY, TOGGLE]


def test_matching_reply_after_the_query_clears_the_request(sp2: Door) -> None:
    """The reply shows the request is already met: no toggle, no warning, and the next
    request is accepted."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, HOLDING).wait(60000)
    assert ttc_packets(sp2, m) == [f"1000 {QUERY}"]
    assert [e for e in sp2.since(m, "log") if e.text.startswith("W ")] == []
    m = sp2.mark()
    hold(sp2, False, HOLDING)
    assert packet_names(ttc_packets(sp2, m)) == [QUERY, TOGGLE]


def test_matching_report_before_the_query_decides_nothing(sp2: Door) -> None:
    """A report read before the query went out may be stale, so even one showing the request
    does not end it: the query still goes out and its reply decides."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING).line_busy()
    sp2.open()
    m = sp2.mark()
    sp2.ttc_hold(True).ttc_state(HOLDING).line_busy(False).transmit()
    sp2.ttc_hold(True)
    assert sp2.logs("W TTC hold not sent: the last request is not finished", m)
    sp2.wait(5000)
    assert ttc_packets(sp2, m) == [f"6000 {QUERY}"]


def test_hold_request_waits_for_the_door_release(sp2: Door) -> None:
    """A door press does not advance the rolling code and its release reuses it 150 ms later;
    a hold request in that gap waits, so the release still pairs with the press."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.open().wait(50).ttc_hold(True).wait(200)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")][:3] == [
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=0",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=0",
        "1150 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=1",
    ]


def test_hold_toggle_waits_for_the_door_release(sp2: Door) -> None:
    """The reply arrives between a door press and its release: the toggle waits for the
    release, which keeps the press's rolling code."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).open().wait(50).ttc_state(COUNTING).wait(200)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")][:4] == [
        "1000 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=0",
        "1000 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=1",
        "1150 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=1",
        "1150 TTC_ACTION nibble=1 byte1=4 byte2=0 code=2",
    ]


def test_hold_confirm_query_waits_for_the_door_release(sp2: Door) -> None:
    """The confirmation query falls due between a door press and its release: it waits for
    the release, which keeps the press's rolling code."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1450).open().wait(200)
    assert [f"{e.t} {e.text}" for e in sp2.since(m, "tx")][2:5] == [
        "2450 DOOR_ACTION nibble=1 byte1=1 byte2=1 code=2",
        "2600 DOOR_ACTION nibble=1 byte1=0 byte2=1 code=2",
        "2600 TTC_GET_STATE nibble=1 byte1=0 byte2=0 code=3",
    ]
