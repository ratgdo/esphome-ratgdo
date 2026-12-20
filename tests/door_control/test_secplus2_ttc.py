"""Security+ 2.0 TTC (time-to-close) with the real Secplus2Door: the opener's TTC state, and the
hold switch, which toggles hold only on a fresh reply to a state query. Every TTC packet goes
through the command queue, so it waits behind a door press's release and on a busy line."""

from __future__ import annotations

import pytest

from .door import OPEN, Door, press_packet, release_packet

COUNTING = 0x02
DISABLED = 0x09
HOLDING = 0x0A
READY = 0x0C
INITIALIZING = 0x0D
HOLD_TOGGLE = "TTC_ACTION nibble=1 byte1=4 byte2=0"
QUERY = "TTC_GET_STATE nibble=1 byte1=0 byte2=0"
# A reply this long after the query went out
REPLY_MS = 100


def packets(door: Door, mark: int, start: int) -> list[str]:
    """TTC packets sent since `mark`, as "<ms after start> <packet>" without the rolling code."""
    return [
        f"{e.t - start} {e.text.rsplit(' code=', 1)[0]}"
        for e in door.since(mark, "tx")
        if " TTC_" in f" {e.text}"
    ]


def names(door: Door, mark: int) -> list[str]:
    """TTC packets sent since `mark`, without their times."""
    return [t for t in door.transmits(mark, codes=False) if t.startswith("TTC_")]


def published(door: Door, mark: int) -> list[str]:
    return [e.text for e in door.since(mark, "publish")]


def hold(door: Door, on: bool, reply: int) -> Door:
    """A switch request, answered REPLY_MS after its query went out."""
    return door.ttc_hold(on).wait(REPLY_MS).ttc_state(reply)


def test_ttc_state_packet_sets_the_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(COUNTING).ttc_state(0x01)  # 0x01 is a wall control's ack, not a state
    assert [e.text for e in sp2.since(m, "received")] == ["ttc TTC_ENABLED_COUNTING"]


@pytest.mark.parametrize("state", [READY, COUNTING])
def test_hold_on_sends_one_toggle(sp2: Door, state: int) -> None:
    sp2.ttc_state(state)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, state).wait(1000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"150 {HOLD_TOGGLE}"]
    # The switch only follows what the opener reports
    assert published(sp2, m) == []


def test_hold_off_while_holding_sends_one_toggle(sp2: Door) -> None:
    sp2.ttc_state(HOLDING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, False, HOLDING).wait(1000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"150 {HOLD_TOGGLE}"]


def test_hold_decided_on_a_fresh_state(sp2: Door) -> None:
    """The cached state is stale (a HOLD at the wall control not broadcast yet): the reply to
    the query shows Holding, so a hold on request sends nothing instead of releasing it."""
    sp2.ttc_state(COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, HOLDING).wait(60000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}"]
    assert published(sp2, m)[-1] == "ttc TTC_ENABLED_HOLDING"


def test_hold_without_a_state_reply_is_refused(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_hold(True).wait(60000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"5000 {QUERY}", f"10000 {QUERY}"]
    assert sp2.logs("W TTC hold not sent: no TTC state reply", m)
    assert published(sp2, m) == ["ttc TTC_ENABLED_COUNTING"]


@pytest.mark.parametrize(
    ("state", "on"), [(HOLDING, True), (READY, False), (COUNTING, False)]
)
def test_hold_request_that_matches_sends_no_toggle(
    sp2: Door, state: int, on: bool
) -> None:
    """The switch seems to show the request already, but the reported state can be stale: ask,
    and send no toggle when the reply matches. The switch gets the state again."""
    sp2.ttc_state(state)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, on, state).wait(60000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}"]
    assert len(published(sp2, m)) == 1  # the switch put back


def test_hold_released_at_the_wall_is_found_by_the_query(sp2: Door) -> None:
    """Holding is reported, but a REL at the wall control has not been broadcast yet: a hold on
    request asks, sees Counting and sends the toggle."""
    sp2.ttc_state(HOLDING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"150 {HOLD_TOGGLE}"]


@pytest.mark.parametrize("state", [DISABLED, INITIALIZING])
def test_hold_refused_until_ttc_is_enabled(sp2: Door, state: int) -> None:
    """Disabled or initializing: send nothing, log why and publish the real state again so the
    switch snaps back."""
    sp2.ttc_state(state)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert sp2.transmits(m) == []
    assert len(published(sp2, m)) == 1
    assert sp2.logs("W TTC hold not sent: TTC state is", m)


def test_hold_refused_while_the_state_is_unknown(sp2: Door) -> None:
    """No TTC, or not reported yet: the same."""
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert sp2.transmits(m) == []
    assert published(sp2, m) == ["ttc TTC_UNKNOWN"]
    assert sp2.logs("W TTC hold not sent: TTC state is TTC_UNKNOWN", m)


def test_hold_is_followed_by_a_quick_state_query(sp2: Door) -> None:
    """The opener can take 25 s to report a hold, so ratgdo asks 1.5 s after the toggle went out
    and stops once answered."""
    sp2.ttc_state(COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1600)
    expected = [f"0 {QUERY}", f"150 {HOLD_TOGGLE}", f"1650 {QUERY}"]
    assert packets(sp2, m, t0) == expected
    sp2.ttc_state(HOLDING).wait(60000)
    assert packets(sp2, m, t0) == expected
    assert published(sp2, m) == ["ttc TTC_ENABLED_HOLDING"]


def test_sync_ttc_query_retried_while_unanswered(sp2: Door) -> None:
    """An opener without TTC never answers: three queries in all, without the sync waiting."""
    m, t0 = sp2.mark(), sp2.now
    sp2.sync_ttc_state().wait(60000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"5000 {QUERY}", f"10000 {QUERY}"]
    assert len(sp2.logs("TTC state queries at sync went unanswered", m)) == 1


def test_sync_ttc_query_stops_once_answered(sp2: Door) -> None:
    m, t0 = sp2.mark(), sp2.now
    sp2.sync_ttc_state().wait(1000).ttc_state(COUNTING).wait(60000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}"]


def test_sync_sends_no_ttc_query_once_the_state_is_known(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.sync_ttc_state().wait(60000)
    assert sp2.transmits(m) == []


def test_ttc_state_counts_as_a_sync_reply(sp2: Door) -> None:
    """A TTC_STATE shows the opener accepts the rolling code, as a STATUS does: no +60 jump."""
    sp2.sync_start().sync_pass()
    sp2.wait(1000).ttc_state(COUNTING).wait(500)
    m = sp2.mark()
    sp2.sync_pass()
    assert not sp2.logs("rolling code +60", m)


def test_state_read_before_the_query_went_out_decides_nothing(sp2: Door) -> None:
    """The query waits for a busy line; a report read meanwhile is older than the query, so it
    does not decide the toggle. The reply once the query goes out does."""
    sp2.ttc_state(COUNTING).line_busy()
    m = sp2.mark()
    sp2.ttc_hold(True).wait(200).ttc_state(HOLDING).wait(1000)
    assert sp2.transmits(m) == []
    sp2.line_busy(False)
    t0 = sp2.now
    sp2.wait(REPLY_MS).ttc_state(COUNTING).wait(1000)
    assert packets(sp2, m, t0) == [f"0 {QUERY}", f"150 {HOLD_TOGGLE}"]


def test_hold_confirm_query_counts_from_transmission(sp2: Door) -> None:
    """A toggle held up by a busy line is confirmed 1.5 s after it goes out."""
    sp2.ttc_state(COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).line_busy().wait(3000).line_busy(False).wait(1600)
    assert packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"3100 {HOLD_TOGGLE}",
        f"4600 {QUERY}",
    ]


def test_hold_confirm_survives_an_unchanged_report(sp2: Door) -> None:
    """A report of the old state before the release takes effect does not end the
    confirmation; the requested state does."""
    sp2.ttc_state(HOLDING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, False, HOLDING).wait(200).ttc_state(HOLDING).wait(1400)
    expected = [f"0 {QUERY}", f"150 {HOLD_TOGGLE}", f"1650 {QUERY}"]
    assert packets(sp2, m, t0) == expected
    sp2.ttc_state(READY).wait(60000)
    assert packets(sp2, m, t0) == expected
    assert not sp2.logs("not confirmed", m)


def test_hold_not_confirmed_is_logged(sp2: Door) -> None:
    """The opener keeps reporting the old state: after the last query, warn with what it
    reports and put the switch back."""
    sp2.ttc_state(COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1600).ttc_state(COUNTING).wait(60000)
    assert packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"150 {HOLD_TOGGLE}",
        f"1650 {QUERY}",
        f"6650 {QUERY}",
        f"11650 {QUERY}",
    ]
    assert sp2.logs(
        "W TTC hold ON not confirmed: the opener reports TTC_ENABLED_COUNTING", m
    )
    assert published(sp2, m)[-1] == "ttc TTC_ENABLED_COUNTING"


def test_unanswered_queries_after_a_toggle_are_logged_once(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(60000)
    assert len(sp2.logs("went unanswered", m)) == 1
    assert sp2.logs("W TTC state queries after a hold toggle went unanswered", m)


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
    sp2.wait(1500).ttc_state(HOLDING).wait(60000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE, QUERY]
    # Confirmed: the next request goes
    m = sp2.mark()
    hold(sp2, False, HOLDING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_queued_toggle_keeps_the_request_until_confirmed(sp2: Door) -> None:
    """The toggle itself meets a busy line: requests stay refused while it waits, then it goes
    out, the state confirms it and the next request is accepted."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).line_busy().wait(5000).ttc_hold(False)
    assert sp2.logs("W TTC hold not sent: the last request is not finished", m)
    sp2.line_busy(False).wait(1600).ttc_state(HOLDING)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE, QUERY]
    m = sp2.mark()
    hold(sp2, False, HOLDING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_toggle_dropped_by_a_stuck_line_ends_the_request(sp2: Door) -> None:
    """A line busy 10 s drops everything queued, the toggle too: the request ends, the switch
    goes back to the reported state and the next request is accepted."""
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).line_busy().wait(11000)
    assert sp2.logs("W TTC hold toggle dropped", m)
    assert published(sp2, m)[-1] == "ttc TTC_ENABLED_COUNTING"
    sp2.line_busy(False)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_hold_request_waits_for_the_door_release(sp2: Door) -> None:
    """A door press does not advance the rolling code and its release reuses it 150 ms later;
    a hold request in that gap waits, so the release still pairs with the press."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.open().wait(50).ttc_hold(True).wait(500)
    sent = sp2.transmits(m)
    code = sent[0].rsplit("=", 1)[1]
    assert sent[:3] == [
        f"{press_packet(OPEN)} code={code}",
        f"{release_packet(OPEN)} code={code}",
        f"{QUERY} code={int(code) + 1}",
    ]


def test_hold_toggle_waits_for_the_door_release(sp2: Door) -> None:
    """The reply arrives between a door press and its release: the toggle waits for the
    release, which keeps the press's rolling code."""
    sp2.sp2_status("CLOSED").ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(150).open().wait(50).ttc_state(COUNTING).wait(500)
    sent = sp2.transmits(m)
    code = sent[1].rsplit("=", 1)[1]
    assert sent[1:4] == [
        f"{press_packet(OPEN)} code={code}",
        f"{release_packet(OPEN)} code={code}",
        f"{HOLD_TOGGLE} code={int(code) + 1}",
    ]
