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
    assert sp2.logs("TTC hold not sent: no TTC state reply", m)
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_COUNTING"]


@pytest.mark.parametrize(
    ("state", "on"), [(HOLDING, True), (READY, False), (COUNTING, False)]
)
def test_hold_request_that_matches_sends_nothing(
    sp2: Door, state: int, on: bool
) -> None:
    """The switch already shows the request; publish the state again so it stays put."""
    sp2.ttc_state(state)
    m = sp2.mark()
    sp2.ttc_hold(on).wait(60000)
    assert sp2.transmits(m) == []
    assert len(sp2.since(m, "publish")) == 1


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
    assert sp2.logs("TTC hold not sent", m)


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


def busy_with_a_pending_query(door: Door) -> None:
    """A sync query waits in the transmit slot, and the state is known to be Counting."""
    door.line_busy()
    door.sync_ttc_state().ttc_state(COUNTING)


def test_hold_toggle_waits_for_a_busy_line(sp2: Door) -> None:
    """A toggle that a waiting packet would make send_command() drop goes once the line frees."""
    busy_with_a_pending_query(sp2)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(2000)
    sp2.line_busy(False).transmit().wait(3000)
    assert packets(sp2, m) == [f"3000 {QUERY}", f"3500 {TOGGLE}", f"5000 {QUERY}"]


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
        "TTC hold on not confirmed: the opener reports TTC_ENABLED_COUNTING", m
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
    assert sp2.logs("the last request is not finished", m)
    assert len(sp2.since(m, "publish")) == 1
    sp2.wait(1300).ttc_state(HOLDING).wait(60000)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"1000 {TOGGLE}", f"2500 {QUERY}"]
    # Confirmed: the next request goes
    m = sp2.mark()
    hold(sp2, False, HOLDING)
    assert [p.split(" ", 1)[1] for p in packets(sp2, m)] == [QUERY, TOGGLE]


def test_hold_retry_rechecks_the_state(sp2: Door) -> None:
    """A report that arrives while the toggle waits for the line is rechecked before sending."""
    busy_with_a_pending_query(sp2)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(200).line_busy(False).transmit()
    sp2.ttc_state(DISABLED).wait(60000)
    assert TOGGLE not in " ".join(packets(sp2, m))
    assert sp2.logs("TTC hold not sent: TTC state is TTC_DISABLED", m)


def test_hold_given_up_on_a_busy_line_republishes(sp2: Door) -> None:
    """The line stays busy: after the last try the switch goes back to the reported state."""
    busy_with_a_pending_query(sp2)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(60000)
    assert sp2.logs("the line stayed busy", m)
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_COUNTING"]
    # And the next request is not refused as outstanding
    m = sp2.mark()
    sp2.ttc_hold(True)
    assert not sp2.logs("not finished", m)


def queued_toggle(door: Door) -> int:
    """A hold on request whose toggle itself meets a busy line and waits in the slot."""
    door.ttc_state(COUNTING)
    m = door.mark()
    door.ttc_hold(True).line_busy().ttc_state(COUNTING)
    return m


def test_queued_toggle_keeps_the_request(sp2: Door) -> None:
    """The toggle stays in the transmit slot: after 5 s say so and put the switch back, but
    keep refusing requests until it goes out, then confirm it."""
    m = queued_toggle(sp2)
    sp2.wait(4900)
    assert not sp2.logs("still waiting", m)
    sp2.wait(100)
    assert [e.t for e in sp2.logs("TTC hold toggle still waiting for the line", m)] == [
        6000
    ]
    assert [e.text for e in sp2.since(m, "publish")] == ["ttc TTC_ENABLED_COUNTING"]
    sp2.wait(10000).ttc_hold(False)
    assert sp2.logs("the last request is not finished", m)
    sp2.line_busy(False).transmit().wait(1500)
    assert packets(sp2, m) == [f"1000 {QUERY}", f"16000 {TOGGLE}", f"17500 {QUERY}"]


def test_requested_state_while_toggle_is_queued(sp2: Door) -> None:
    """The opener reports the requested state (a HOLD at the wall control) while the toggle
    still waits for the line: warn that an unneeded toggle is pending, and keep the request
    until it goes out."""
    m = queued_toggle(sp2)
    sp2.wait(1000).ttc_state(HOLDING)
    assert sp2.logs("an unneeded hold toggle is still waiting for the line", m)
    sp2.ttc_hold(False)
    assert sp2.logs("the last request is not finished", m)
