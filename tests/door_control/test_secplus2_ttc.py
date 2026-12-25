"""Security+ 2.0 TTC (time-to-close) with the real Secplus2Door: the opener's TTC state, and the
hold switch, which toggles hold only on a fresh reply to a state query. Every TTC packet goes
through the command queue, so it waits behind a door press's release and on a busy line."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import (
    HOLD_TOGGLE_PACKET as HOLD_TOGGLE,
    OPEN,
    TTC_COUNTDOWN_QUERY_PACKET as COUNTDOWN_QUERY,
    TTC_DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_INITIALIZING_ENABLED,
    TTC_LIMIT_QUERY_PACKET as LIMIT_QUERY,
    TTC_QUERY_PACKET as QUERY,
    TTC_REPLY_MS as REPLY_MS,
    TTC_UNDECODED as UNDECODED,
    Door,
    press_packet,
    queue_ttc,
    release_packet,
    ttc_names as names,
    ttc_packets,
    ttc_report,
)


def hold(door: Door, on: bool, reply: int) -> Door:
    """A switch request, answered REPLY_MS after its query went out."""
    return door.ttc_hold(on).wait(REPLY_MS).ttc_state(reply)


def test_ttc_state_packet_sets_the_state(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(COUNTING)
    assert [e.text for e in sp2.since(m, "received")] == ["ttc Counting"]


@pytest.mark.parametrize(
    ("state", "on"), [(READY, True), (COUNTING, True), (HOLDING, False)]
)
def test_hold_request_sends_one_toggle(sp2: Door, state: int, on: bool) -> None:
    ttc_report(sp2, state)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, on, state).wait(1000)
    assert ttc_packets(sp2, m, t0) == [f"0 {QUERY}", f"150 {HOLD_TOGGLE}"]
    # The switch only follows what the opener reports
    assert sp2.published(m, "ttc ") == []


@pytest.mark.parametrize(
    ("cached", "on", "reply", "shown"),
    [
        (HOLDING, True, HOLDING, ["ttc Holding"]),
        (READY, False, READY, ["ttc Ready"]),
        (COUNTING, False, COUNTING, ["ttc Counting"]),
        # The cached state is stale (a HOLD at the wall control not broadcast yet): the reply
        # shows Holding, so a hold on request sends nothing instead of releasing it
        (COUNTING, True, HOLDING, ["ttc Holding", "ttc Holding"]),
    ],
)
def test_hold_request_that_matches_the_reply_sends_no_toggle(
    sp2: Door, cached: int, on: bool, reply: int, shown: list[str]
) -> None:
    """The switch can seem to show the request already, but the reported state can be stale:
    ask, and send no toggle when the reply matches. The switch gets the state again."""
    ttc_report(sp2, cached)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, on, reply).wait(60000)
    assert ttc_packets(sp2, m, t0) == [f"0 {QUERY}"]
    assert sp2.published(m, "ttc ") == shown


def test_hold_without_a_state_reply_is_refused(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_hold(True).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"5000 {QUERY}",
        f"10000 {QUERY}",
    ]
    assert sp2.log_texts("TTC hold", m) == ["W TTC hold not sent: no TTC state reply"]
    assert sp2.published(m) == ["ttc Counting"]


def test_hold_released_at_the_wall_is_found_by_the_query(sp2: Door) -> None:
    """A hold request whose query finds Counting toggles, and asks for the countdown."""
    ttc_report(sp2, HOLDING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"150 {COUNTDOWN_QUERY}",
        f"300 {HOLD_TOGGLE}",
    ]


@pytest.mark.parametrize(
    ("state", "label"),
    [
        (UNDECODED, "Unknown"),  # no TTC, or not reported yet
        (TTC_DISABLED, "Disabled"),
        (TTC_INITIALIZING_ENABLED, "Init (enabled)"),
    ],
)
def test_hold_refused_until_ttc_is_enabled(sp2: Door, state: int, label: str) -> None:
    """Send nothing, log why and publish the real state again so the switch snaps back."""
    ttc_report(sp2, state)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.published(m, "ttc ") == [f"ttc {label}"]
    assert sp2.ttc_log_texts(mark=m) == [f"W TTC hold not sent: TTC state is {label}"]


def test_hold_refused_when_the_reply_shows_ttc_turned_off(sp2: Door) -> None:
    """Turned off at the wall since the last report: a toggle would do nothing."""
    ttc_report(sp2, READY)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, TTC_DISABLED).wait(60000)
    assert ttc_packets(sp2, m, t0) == [f"0 {QUERY}"]
    assert sp2.log_texts("TTC hold", m) == [
        "W TTC hold not sent: TTC state is Disabled"
    ]


def test_hold_refused_when_the_queue_is_full_at_the_reply(sp2: Door) -> None:
    """A toggle dropped by a full queue would leave the request waiting for it."""
    ttc_report(sp2, READY).ttc_hold(True).wait(REPLY_MS).line_busy()
    queue_ttc(sp2, range(sp2.queue_size))
    m = sp2.mark()
    sp2.ttc_state(READY)
    assert sp2.log_texts("too full", m) == ["W Queue too full for 1 commands"]
    sp2.free_line(5000)
    assert HOLD_TOGGLE not in sp2.transmits(m, codes=False)
    m = sp2.mark()
    hold(sp2, True, READY).wait(1000)
    assert HOLD_TOGGLE in sp2.transmits(m, codes=False)


def test_hold_is_followed_by_a_quick_state_query(sp2: Door) -> None:
    """The opener can take 25 s to report a hold, so ratgdo asks 1.5 s after the toggle went out
    and stops once answered."""
    ttc_report(sp2, COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1600)
    expected = [f"0 {QUERY}", f"150 {HOLD_TOGGLE}", f"1650 {QUERY}"]
    assert ttc_packets(sp2, m, t0) == expected
    sp2.ttc_state(HOLDING).wait(60000)
    assert ttc_packets(sp2, m, t0) == expected
    assert sp2.published(m, "ttc ") == ["ttc Holding"]


def test_sync_ttc_query_retried_while_unanswered(sp2: Door) -> None:
    """No TTC: three state queries and nothing else, the sync not waiting."""
    m, t0 = sp2.mark(), sp2.now
    sp2.sync_ttc().wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"5000 {QUERY}",
        f"10000 {QUERY}",
    ]
    assert sp2.ttc_log_texts(mark=m) == [
        "D TTC state queries at sync went unanswered; the opener may not have TTC"
    ]


def test_sync_ttc_query_stops_once_answered(sp2: Door) -> None:
    """A state reply ends the state queries, then asks for the limit and the countdown."""
    m, t0 = sp2.mark(), sp2.now
    sp2.sync_ttc().wait(1000).ttc_state(COUNTING).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"1000 {LIMIT_QUERY}",
        f"1150 {COUNTDOWN_QUERY}",
    ]


def test_sync_limit_answered_is_not_asked_again(sp2: Door) -> None:
    m, t0 = sp2.mark(), sp2.now
    sp2.sync_ttc().wait(500).ttc_limit(600).wait(500).ttc_state(COUNTING)
    sp2.wait(60000)
    assert ttc_packets(sp2, m, t0) == [f"0 {QUERY}", f"1000 {COUNTDOWN_QUERY}"]


def test_state_report_asks_for_an_unknown_limit(sp2: Door) -> None:
    """Any state report asks for an unknown limit (Counting also for the countdown)."""
    m = sp2.mark()
    sp2.ttc_state(COUNTING).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY, COUNTDOWN_QUERY]


def test_second_state_report_while_the_limit_query_waits_asks_once(sp2: Door) -> None:
    """A limit query still queued behind a busy line is not asked again."""
    m = sp2.mark()
    sp2.line_busy().ttc_state(READY).wait(500).ttc_state(READY)
    sp2.line_busy(False).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]


@pytest.mark.parametrize(
    "first",
    [pytest.param(READY, id="ready"), pytest.param(TTC_DISABLED, id="disabled")],
)
def test_lost_limit_reply_is_asked_again_on_the_next_state_report(
    sp2: Door, first: int
) -> None:
    """A limit query sent with no TTC_LIMIT before the next state report was lost: asked once more."""
    sp2.ttc_state(first).wait(1000)  # the limit query goes out; its reply is lost
    m = sp2.mark()
    sp2.ttc_state(READY).wait(REPLY_MS).ttc_limit(600).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
    assert sp2.published(m)[-2:] == ["limit 600", "select 10"]


def test_opener_never_answering_the_limit_gets_one_query_per_state_report(
    sp2: Door,
) -> None:
    """No loop: a limit query brings no state report, so each report asks at most once."""
    m = sp2.mark()
    sp2.ttc_state(READY).wait(5000).ttc_state(READY).wait(5000).ttc_state(READY)
    sp2.wait(120000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY] * 3


def test_ttc_back_on_asks_for_the_limit_again(sp2: Door) -> None:
    """TTC turned on again can carry a new limit: asked once more after the last reply."""
    ttc_report(sp2, TTC_DISABLED).ttc_limit(600)
    m = sp2.mark()
    sp2.ttc_state(READY).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]


@pytest.mark.parametrize(
    "refresh",
    [
        pytest.param(
            lambda d: d.ttc_state(TTC_DISABLED).ttc_state(READY), id="back-on"
        ),
        pytest.param(lambda d: d.ttc_set_limit_seen(300), id="set-elsewhere"),
    ],
)
def test_lost_limit_refresh_is_asked_again_on_the_next_state_report(
    sp2: Door, refresh: Callable[[Door], Door]
) -> None:
    """A refresh of a known limit whose reply is lost is asked once more at the next report."""
    ttc_report(sp2, READY).ttc_limit(600)
    refresh(sp2).wait(1000)  # the limit query goes out; its reply is lost
    m = sp2.mark()
    sp2.ttc_state(READY).wait(REPLY_MS).ttc_limit(300).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
    assert sp2.published(m)[-2:] == ["limit 300", "select 5"]


def test_earlier_limit_reply_does_not_settle_a_refresh_still_queued(sp2: Door) -> None:
    """A TTC_LIMIT that comes while the refresh still waits answers something earlier: the refresh
    is still owed, so when its own reply is lost the next state report asks again."""
    ttc_report(sp2, READY).ttc_limit(600)
    sp2.line_busy().ttc_set_limit_seen(300).wait(
        500
    )  # the refresh waits behind the busy line
    sp2.ttc_limit(600)  # a late reply to an earlier query
    sp2.line_busy(False).wait(1000)  # the refresh goes out; its reply is lost
    m = sp2.mark()
    sp2.ttc_state(READY).wait(REPLY_MS).ttc_limit(300).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
    assert sp2.published(m)[-2:] == ["limit 300", "select 5"]


def test_known_limit_is_not_asked_on_a_state_report(sp2: Door) -> None:
    ttc_report(sp2, READY).ttc_limit(600)
    m = sp2.mark()
    sp2.ttc_state(READY).wait(60000)
    assert sp2.transmits(m) == []


@pytest.mark.parametrize(
    ("known", "sent"),
    [
        pytest.param(lambda d: ttc_report(d, READY).ttc_limit(600), [], id="all-known"),
        pytest.param(
            lambda d: ttc_report(d, COUNTING).ttc_limit(600),
            [COUNTDOWN_QUERY],
            id="counting",
        ),
        pytest.param(
            lambda d: d.ttc_state(READY).wait(1000),  # its limit query unanswered
            [LIMIT_QUERY],
            id="limit-unknown",
        ),
    ],
)
def test_sync_asks_only_for_what_is_missing(
    sp2: Door, known: Callable[[Door], Door], sent: list[str]
) -> None:
    """With the state known, a sync asks for the countdown while counting and an unknown limit."""
    known(sp2)
    m = sp2.mark()
    sp2.sync_ttc().wait(60000)
    assert sp2.transmits(m, codes=False) == sent


def test_ttc_state_counts_as_a_sync_reply(sp2: Door) -> None:
    """A TTC_STATE shows the opener accepts the rolling code, as a STATUS does: no +60 jump."""
    sp2.sync_start().sync_pass()
    sp2.wait(1000).ttc_state(COUNTING).wait(500)
    m = sp2.mark()
    sp2.sync_pass()
    assert sp2.log_texts("rolling code", m) == []


def test_state_read_before_the_query_went_out_decides_nothing(sp2: Door) -> None:
    """The query waits for a busy line; a report read meanwhile is older than the query, so it
    does not decide the toggle. The reply once the query goes out does."""
    ttc_report(sp2, COUNTING).line_busy()
    m = sp2.mark()
    sp2.ttc_hold(True).wait(200).ttc_state(HOLDING).wait(1000)
    assert sp2.transmits(m) == []
    sp2.line_busy(False)
    t0 = sp2.now
    sp2.wait(REPLY_MS).ttc_state(COUNTING).wait(1000)
    # The Holding report dropped the countdown: Counting asks for it again
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"150 {COUNTDOWN_QUERY}",
        f"300 {HOLD_TOGGLE}",
    ]


def test_hold_confirm_query_counts_from_transmission(sp2: Door) -> None:
    """A toggle held up by a busy line is confirmed 1.5 s after it goes out."""
    ttc_report(sp2, COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).line_busy().wait(3000).line_busy(False).wait(1600)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"3100 {HOLD_TOGGLE}",
        f"4600 {QUERY}",
    ]


def test_hold_confirm_survives_an_unchanged_report(sp2: Door) -> None:
    """A report of the old state before the release takes effect does not end the
    confirmation; the requested state does."""
    ttc_report(sp2, HOLDING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, False, HOLDING).wait(200).ttc_state(HOLDING).wait(1400)
    expected = [f"0 {QUERY}", f"150 {HOLD_TOGGLE}", f"1650 {QUERY}"]
    assert ttc_packets(sp2, m, t0) == expected
    sp2.ttc_state(READY).wait(60000)
    assert ttc_packets(sp2, m, t0) == expected
    assert sp2.ttc_log_texts(mark=m) == []


def test_hold_not_confirmed_is_logged(sp2: Door) -> None:
    """The opener keeps reporting the old state: after the last query, warn with what it
    reports and put the switch back."""
    ttc_report(sp2, COUNTING)
    m, t0 = sp2.mark(), sp2.now
    hold(sp2, True, COUNTING).wait(1600).ttc_state(COUNTING).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {QUERY}",
        f"150 {HOLD_TOGGLE}",
        f"1650 {QUERY}",
        f"6650 {QUERY}",
        f"11650 {QUERY}",
    ]
    assert sp2.ttc_log_texts(mark=m) == [
        "W TTC hold ON not confirmed: the opener reports Counting"
    ]
    assert sp2.published(m, "ttc ") == ["ttc Counting"]


def test_unanswered_queries_after_a_toggle_are_logged_once(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(60000)
    assert sp2.ttc_log_texts(mark=m) == [
        "W TTC state queries after a hold toggle went unanswered"
    ]


def test_undecoded_ttc_state_is_logged(sp2: Door) -> None:
    """A wall control's 0x01 ack is dropped silently; any other unknown byte1 is logged."""
    m = sp2.mark()
    sp2.ttc_state(0x01).ttc_state(UNDECODED)
    assert [e.text for e in sp2.since(m, "log")] == ["D Unknown TTC state 0x05"]


@pytest.mark.parametrize("second", [True, False])
def test_one_hold_request_at_a_time(sp2: Door, second: bool) -> None:
    """A second request before the first is confirmed is refused: from Counting two toggles
    would set and release the hold, and a reversal would race the first."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(200).ttc_hold(second)
    assert sp2.ttc_log_texts(mark=m) == [
        "W TTC hold not sent: the last TTC request is not finished"
    ]
    sp2.wait(1500).ttc_state(HOLDING).wait(60000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE, QUERY]
    # Confirmed: the next request goes
    m = sp2.mark()
    hold(sp2, False, HOLDING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_queued_toggle_keeps_the_request_until_confirmed(sp2: Door) -> None:
    """The toggle itself meets a busy line: requests stay refused while it waits, then it goes
    out, the state confirms it and the next request is accepted."""
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    hold(sp2, True, COUNTING).line_busy().wait(5000).ttc_hold(False)
    assert sp2.ttc_log_texts(mark=m) == [
        "W TTC hold not sent: the last TTC request is not finished"
    ]
    sp2.line_busy(False).wait(1600).ttc_state(HOLDING)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE, QUERY]
    m = sp2.mark()
    hold(sp2, False, HOLDING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_toggle_dropped_by_a_stuck_line_ends_the_request(sp2: Door) -> None:
    """A line busy 10 s drops everything queued, the toggle too: the request ends, the switch
    goes back to the reported state and the next request is accepted."""
    ttc_report(sp2, COUNTING).ttc_limit(600)
    m = sp2.mark()
    hold(sp2, True, COUNTING).line_busy().wait(11000)
    assert sp2.ttc_log_texts(mark=m) == ["W TTC hold toggle dropped"]
    assert sp2.published(m, "ttc ") == ["ttc Counting"]
    sp2.line_busy(False)
    m = sp2.mark()
    hold(sp2, True, COUNTING).wait(1000)
    assert names(sp2, m) == [QUERY, HOLD_TOGGLE]


def test_hold_request_waits_for_the_door_release(sp2: Door) -> None:
    """A door press does not advance the rolling code and its release reuses it 150 ms later;
    a hold request in that gap waits, so the release still pairs with the press."""
    ttc_report(sp2.sp2_status("CLOSED"), COUNTING)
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
    ttc_report(sp2.sp2_status("CLOSED"), COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(150).open().wait(50).ttc_state(COUNTING).wait(500)
    sent = sp2.transmits(m)
    code = sent[1].rsplit("=", 1)[1]
    assert sent[1:4] == [
        f"{press_packet(OPEN)} code={code}",
        f"{release_packet(OPEN)} code={code}",
        f"{HOLD_TOGGLE} code={int(code) + 1}",
    ]


@pytest.mark.parametrize(
    ("lead", "lead_ms"),
    [
        (0x01, 0),  # AWAITING_STATE: only a wall control's ack since the query went out
        (COUNTING, 1000),  # TOGGLE_SENT: the reply queued the toggle, which went out
    ],
)
def test_undecoded_reply_ends_the_hold_request(
    sp2: Door, lead: int, lead_ms: int
) -> None:
    """A byte the request cannot read ends it at once, naming the byte, instead of a later
    warning that blames the opener for not answering."""
    ttc_report(sp2, COUNTING)
    sp2.ttc_hold(True).wait(REPLY_MS)
    m = sp2.mark()
    sp2.ttc_state(lead).wait(lead_ms).ttc_state(UNDECODED).wait(60000)
    assert sp2.ttc_log_texts(mark=m) == [
        "W TTC hold request ended: unknown TTC state 0x05"
    ]
    assert sp2.published(m, "ttc ") == ["ttc Counting"]


@pytest.mark.parametrize(
    ("busy_at_hold", "lead", "sent"),
    [
        # QUERYING: the query still waits for the line
        (True, 0x01, [QUERY, HOLD_TOGGLE, QUERY]),
        # TOGGLE_QUEUED: the reply queued the toggle, which waits for the line
        (False, COUNTING, [HOLD_TOGGLE, QUERY]),
    ],
)
def test_undecoded_byte_while_a_packet_waits_keeps_the_request(
    sp2: Door, busy_at_hold: bool, lead: int, sent: list[str]
) -> None:
    """Before the query or the toggle goes out, a byte the request cannot read decides nothing,
    as any report then does: the request goes on, so a queued toggle is still tracked."""
    ttc_report(sp2, COUNTING)
    sp2.line_busy(busy_at_hold).ttc_hold(True).wait(REPLY_MS).ttc_state(lead)
    sp2.line_busy()
    m = sp2.mark()
    sp2.ttc_state(UNDECODED).line_busy(False).wait(REPLY_MS).ttc_state(COUNTING)
    sp2.wait(1600)
    assert names(sp2, m) == sent
    assert sp2.ttc_log_texts(mark=m) == ["D Unknown TTC state 0x05"]


def test_report_waits_unread_while_a_release_waits_for_the_line(sp2: Door) -> None:
    """Secplus2::loop() reads nothing while a door press's release waits for a busy line, so a
    reply that arrives then decides the hold request only once the release has gone out."""
    ttc_report(sp2.sp2_status("CLOSED"), COUNTING)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(200).open().wait(50).line_busy().wait(200)
    sp2.ttc_state(COUNTING).wait(100)
    assert sp2.since(m, "received") == []
    assert sp2.transmits(m, codes=False) == [QUERY, press_packet(OPEN)]
    sp2.line_busy(False).wait(500)
    assert [e.text for e in sp2.since(m, "received")] == ["ttc Counting"]
    assert sp2.transmits(m, codes=False) == [
        QUERY,
        press_packet(OPEN),
        release_packet(OPEN),
        HOLD_TOGGLE,
    ]


# With no entity showing the limit or the countdown, nothing asks for them


def test_sync_without_ttc_values_asks_only_for_the_state(
    sp2_no_ttc_values: Door,
) -> None:
    door = sp2_no_ttc_values
    m = door.mark()
    door.sync_ttc().wait(1000).ttc_state(COUNTING).wait(60000)
    assert door.transmits(m, codes=False) == [QUERY]


def test_ttc_back_on_without_ttc_values_asks_nothing(sp2_no_ttc_values: Door) -> None:
    door = sp2_no_ttc_values
    door.ttc_state(TTC_DISABLED)
    m = door.mark()
    door.ttc_state(READY).ttc_state(COUNTING).wait(60000)
    assert door.transmits(m) == []


def test_limit_set_elsewhere_without_ttc_values_asks_nothing(
    sp2_no_ttc_values: Door,
) -> None:
    door = sp2_no_ttc_values
    m = door.mark()
    door.ttc_set_limit_seen(300).wait(60000)
    assert door.transmits(m) == []


def test_limit_query_a_full_queue_refuses_is_asked_at_the_next_state_report(
    sp2: Door,
) -> None:
    """A limit query that does not fit is not taken as queued, so the next report asks."""
    sp2.line_busy()
    queue_ttc(sp2, range(sp2.queue_size))
    m = sp2.mark()
    sp2.ttc_state(READY)
    assert sp2.log_texts("too full", m) == ["W Queue too full for 1 commands"]
    sp2.free_line(5000)
    m = sp2.mark()
    sp2.ttc_state(READY).wait(60000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
