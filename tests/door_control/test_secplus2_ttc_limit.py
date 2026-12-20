"""Security+ 2.0 auto close limit and countdown with the real Secplus2Door: the limit and
countdown sensors, the "Auto close time" select, which shows the option nearest the opener's
limit, and the guarded set, which sends only the select's times, only with the door closed and
still and TTC idle, one request at a time, and reads the limit back without ever resending."""

from __future__ import annotations

import pytest

from components.ratgdo.select import TTC_LIMIT_MINUTES, TTC_LIMIT_OPTIONS

from .door import (
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_INITIALIZING_ENABLED,
    TTC_QUERY_PACKET as STATE_QUERY,
    Door,
)

LIMIT_QUERY = "TTC_GET_LIMIT nibble=1 byte1=0 byte2=0"
DISABLE = "TTC_ACTION nibble=1 byte1=5 byte2=0"
CLOSING_ALERT = 0x0B
UNDECODED = 0x05  # not a TtcState: the state stays unknown
# The limit the opener reports before each request: 10 minutes
BEFORE = 600
# A reply this long after the query went out
REPLY_MS = 100
# A limit request reads the limit back this long after its packet went out
CONFIRM_MS = 1500
# Packets go out at least this far apart (Secplus2Door::TX_MIN_GAP_MS)
GAP_MS = 150


def set_packet(seconds: int) -> str:
    return f"TTC_SET_LIMIT nibble=1 byte1={seconds >> 8} byte2={seconds & 0xFF}"


def ttc_packets(door: Door, mark: int, start: int) -> list[str]:
    """The TTC packets sent since mark, as "<ms after start> <packet>" without the code."""
    return [
        f"{e.t - start} {e.text.rsplit(' code=', 1)[0]}"
        for e in door.since(mark, "tx")
        if e.text.startswith("TTC_")
    ]


def published(door: Door, mark: int) -> list[str]:
    return [e.text for e in door.since(mark, "publish")]


def idle(door: Door, state: int = READY, limit: int = BEFORE) -> Door:
    """The door closed and still, TTC in this state with this limit."""
    return door.sp2_status("CLOSED").ttc_state(state).ttc_limit(limit)


def set_and_read_back(door: Door, seconds: int, reply: int) -> Door:
    """A select request, and the opener's limit REPLY_MS after the read-back query went out."""
    return door.ttc_set_limit(seconds).wait(CONFIRM_MS + REPLY_MS).ttc_limit(reply)


def test_select_options_match_the_build(sp2: Door) -> None:
    """The select's options (Python) and the times the C++ accepts are the same list."""
    count = sp2.lib.dc_ttc_limit_option_count()
    assert count == len(TTC_LIMIT_MINUTES) == len(TTC_LIMIT_OPTIONS)
    seconds = [sp2.lib.dc_ttc_limit_option_seconds(i) for i in range(count)]
    assert seconds == [minutes * 60 for minutes in TTC_LIMIT_MINUTES]
    assert TTC_LIMIT_OPTIONS == [
        "Off",
        "1 minute",
        "5 minutes",
        "10 minutes",
        "15 minutes",
        "20 minutes",
        "30 minutes",
        "60 minutes",
        "90 minutes",
    ]


@pytest.mark.parametrize(
    ("seconds", "minutes"), [(60, 1), (300, 5), (3600, 60), (5400, 90)]
)
def test_limit_reply_is_published(sp2: Door, seconds: int, minutes: int) -> None:
    """A TTC_LIMIT: the sensor gets the seconds, the select the matching option."""
    m = sp2.mark()
    sp2.ttc_limit(seconds)
    assert published(sp2, m) == [f"limit {seconds}", f"select {minutes}"]
    assert sp2.transmits(m) == []


@pytest.mark.parametrize(
    ("seconds", "minutes"),
    [
        (420, 5),  # 7 minutes
        (3000, 60),  # 50 minutes
        (20, 1),  # under a minute: still on, so not Off
        (10800, 90),  # 3 hours
    ],
)
def test_custom_limit_shows_the_nearest_option(
    sp2: Door, seconds: int, minutes: int
) -> None:
    """A limit set at a wall control that the select does not offer: the sensor shows it exactly,
    the select the nearest time, and nothing is sent."""
    sp2.sp2_status("CLOSED").ttc_state(READY)
    m = sp2.mark()
    sp2.ttc_limit(seconds).wait(60000)
    assert published(sp2, m) == [f"limit {seconds}", f"select {minutes}"]
    assert sp2.transmits(m) == []


@pytest.mark.parametrize(
    ("seconds", "minutes"),
    [
        (2700, 30),  # 45 minutes: as near 30 as 60
        (180, 1),  # 3 minutes: as near 1 as 5
        (4500, 60),  # 75 minutes: as near 60 as 90
    ],
)
def test_custom_limit_tie_shows_the_shorter_option(
    sp2: Door, seconds: int, minutes: int
) -> None:
    sp2.sp2_status("CLOSED").ttc_state(READY)
    m = sp2.mark()
    sp2.ttc_limit(seconds).wait(60000)
    assert published(sp2, m) == [f"limit {seconds}", f"select {minutes}"]
    assert sp2.transmits(m) == []


def test_disabled_state_shows_off(sp2: Door) -> None:
    """TTC disabled: the select shows Off; the sensor keeps the limit the opener reported."""
    sp2.ttc_state(READY).ttc_limit(BEFORE)
    m = sp2.mark()
    sp2.ttc_state(DISABLED)
    assert published(sp2, m) == ["ttc Disabled", "select 0"]


def test_limit_while_disabled_keeps_the_select_off(sp2: Door) -> None:
    """The opener can keep a limit while disabled (a sync reads the state, then the limit): the
    sensor shows it, the select stays Off."""
    sp2.ttc_state(DISABLED)
    m = sp2.mark()
    sp2.ttc_limit(BEFORE)
    assert published(sp2, m) == [f"limit {BEFORE}", "select 0"]


def test_limit_read_again_when_ttc_comes_back_on(sp2: Door) -> None:
    """Auto close turned on without a TTC_SET_LIMIT on the line: read the limit it runs with."""
    sp2.ttc_state(DISABLED).ttc_limit(BEFORE)
    m = sp2.mark()
    sp2.ttc_state(READY).wait(1000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
    assert published(sp2, m) == ["ttc Ready", "select 10"]


def test_countdown_published_while_counting(sp2: Door) -> None:
    sp2.ttc_state(COUNTING)
    m = sp2.mark()
    sp2.ttc_countdown(240).wait(60000).ttc_countdown(180)
    assert published(sp2, m) == ["countdown 240", "countdown 180"]
    assert sp2.transmits(m) == []


def test_countdown_unknown_once_counting_ends(sp2: Door) -> None:
    sp2.ttc_state(COUNTING).ttc_countdown(240)
    m = sp2.mark()
    sp2.ttc_state(HOLDING)
    assert published(sp2, m) == ["ttc Holding", "countdown -1"]


@pytest.mark.parametrize(("state", "label"), [(HOLDING, "Holding"), (READY, "Ready")])
def test_countdown_while_not_counting_queries_the_state(
    sp2: Door, state: int, label: str
) -> None:
    """The opener counts only while counting: the state shown is stale. Warn and ask, without
    setting the state or showing the countdown."""
    sp2.ttc_state(state)
    m = sp2.mark()
    sp2.ttc_countdown(240).wait(1000)
    assert sp2.log_texts(" TTC ", m) == [
        f"W TTC countdown 240s while the state is {label}: querying the state"
    ]
    assert sp2.transmits(m, codes=False) == [STATE_QUERY]
    assert published(sp2, m) == []


def test_countdown_zero_while_ready_is_ignored(sp2: Door) -> None:
    """A zero countdown says nothing is counting: no warning and no query."""
    sp2.ttc_state(READY)
    m = sp2.mark()
    sp2.ttc_countdown(0).wait(1000)
    assert sp2.log_texts(" TTC ", m) == [
        "D TTC countdown 0s ignored: the state is Ready"
    ]
    assert sp2.transmits(m) == []
    assert published(sp2, m) == []


def test_limit_set_by_another_device_is_read_back(sp2: Door) -> None:
    sp2.ttc_state(READY)
    m = sp2.mark()
    sp2.ttc_set_limit_seen(420).wait(1000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]
    assert published(sp2, m) == []


@pytest.mark.parametrize("state", [READY, HOLDING, DISABLED])
@pytest.mark.parametrize("seconds", [60, 300, 900, 5400])
def test_set_sends_the_limit_and_reads_it_back(
    sp2: Door, state: int, seconds: int
) -> None:
    idle(sp2, state)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_set_limit(seconds).wait(CONFIRM_MS + REPLY_MS)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(seconds)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
    ]


def test_set_confirmed_by_a_matching_read_back(sp2: Door) -> None:
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    set_and_read_back(sp2, 300, 300).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
    ]
    assert sp2.log_texts(" TTC limit", m) == [
        "D Set TTC limit: 300s",
        "D TTC limit 300s confirmed",
    ]
    assert published(sp2, m) == ["limit 300", "select 5"]
    # Finished: the next request goes
    m = sp2.mark()
    sp2.ttc_set_limit(600).wait(100)
    assert sp2.transmits(m, codes=False) == [set_packet(600)]


@pytest.mark.parametrize(
    ("reply", "minutes"),
    [
        (600, 10),  # unchanged: the opener did not take it
        (420, 5),  # custom: shown as 5 minutes, but not the 300 s sent
    ],
)
def test_set_mismatched_read_back_snaps_back_without_resend(
    sp2: Door, reply: int, minutes: int
) -> None:
    """The read-back compares exact seconds, not the option shown: warn, put the select on
    the opener's value, and never send again."""
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    set_and_read_back(sp2, 300, reply).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
    ]
    assert sp2.log_texts("not confirmed", m) == [
        f"W TTC limit 300s not confirmed: the opener reports {reply}s"
    ]
    assert published(sp2, m)[-1] == f"select {minutes}"


def test_set_without_a_read_back_snaps_back(sp2: Door) -> None:
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_set_limit(300).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
        f"{CONFIRM_MS + 5000} {LIMIT_QUERY}",
        f"{CONFIRM_MS + 10000} {LIMIT_QUERY}",
    ]
    assert sp2.log_texts("not confirmed", m) == [
        "W TTC limit 300s not confirmed: no reply"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]


def test_reply_read_before_the_read_back_query_decides_nothing(sp2: Door) -> None:
    """A TTC_LIMIT that arrives before the read-back query went out (an older query's reply) is
    shown, but only the reply to the read-back decides."""
    idle(sp2)
    m = sp2.mark()
    sp2.ttc_set_limit(300).wait(200).ttc_limit(BEFORE)
    assert sp2.log_texts("not confirmed", m) == []
    sp2.wait(CONFIRM_MS).ttc_limit(300)
    assert sp2.log_texts(" TTC limit", m)[-1] == "D TTC limit 300s confirmed"


def test_off_sends_disable_and_is_confirmed_by_the_disabled_state(sp2: Door) -> None:
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_set_limit(0).wait(CONFIRM_MS + REPLY_MS).ttc_state(DISABLED).wait(60000)
    assert ttc_packets(sp2, m, t0) == [f"0 {DISABLE}", f"{CONFIRM_MS} {STATE_QUERY}"]
    assert sp2.log_texts(" TTC limit", m) == [
        "D Set TTC limit: 0s",
        "D TTC limit 0s confirmed",
    ]
    assert published(sp2, m) == ["ttc Disabled", "select 0"]


def test_set_from_disabled_needs_ttc_back_on(sp2: Door) -> None:
    """A time sent while Disabled reads the limit back, then the state: the limit alone does not
    show auto close is on again."""
    idle(sp2, DISABLED)
    m, t0 = sp2.mark(), sp2.now
    set_and_read_back(sp2, 300, 300).wait(REPLY_MS).ttc_state(READY).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
        f"{CONFIRM_MS + GAP_MS} {STATE_QUERY}",
        # TTC back on: the limit it runs with is read again
        f"{CONFIRM_MS + 2 * GAP_MS} {LIMIT_QUERY}",
    ]
    assert sp2.log_texts(" TTC limit", m) == [
        "D Set TTC limit: 300s",
        "D TTC limit 300s read back; reading the TTC state",
        "D TTC limit 300s confirmed",
    ]
    assert published(sp2, m)[-1] == "select 5"


def test_set_from_disabled_that_stays_disabled_snaps_back(sp2: Door) -> None:
    """The limit reads back but auto close stays off: warn, the select goes back to Off, and
    nothing is sent again."""
    idle(sp2, DISABLED)
    m, t0 = sp2.mark(), sp2.now
    set_and_read_back(sp2, 300, 300).wait(REPLY_MS).ttc_state(DISABLED).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
        f"{CONFIRM_MS + GAP_MS} {STATE_QUERY}",
    ]
    assert sp2.log_texts("not confirmed", m) == [
        "W TTC limit 300s not confirmed: the opener reports TTC Disabled"
    ]
    assert published(sp2, m)[-1] == "select 0"


def test_off_not_confirmed_snaps_back_without_resend(sp2: Door) -> None:
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_set_limit(0).wait(CONFIRM_MS + REPLY_MS).ttc_state(READY).wait(60000)
    assert ttc_packets(sp2, m, t0) == [f"0 {DISABLE}", f"{CONFIRM_MS} {STATE_QUERY}"]
    assert sp2.log_texts("not confirmed", m) == [
        "W TTC limit 0s not confirmed: the opener reports TTC Ready"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]


def test_limit_dropped_by_a_stuck_line_snaps_back(sp2: Door) -> None:
    idle(sp2).line_busy()
    m = sp2.mark()
    sp2.ttc_set_limit(300).wait(11000)
    assert sp2.log_texts(" TTC limit", m) == [
        "D Set TTC limit: 300s",
        "W TTC limit dropped",
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]
    sp2.line_busy(False)
    m = sp2.mark()
    sp2.ttc_set_limit(300).wait(100)
    assert sp2.transmits(m, codes=False) == [set_packet(300)]


# Each guard refuses without sending, logs why and puts the select back on the opener's value


def assert_refused(door: Door, mark: int, log: str) -> None:
    door.wait(60000)
    assert door.transmits(mark) == []
    assert door.log_texts("TTC limit not sent", mark) == [log]
    assert published(door, mark) == [f"limit {BEFORE}", "select 10"]


@pytest.mark.parametrize("seconds", [30, 120, 2700, 7200])
def test_set_refuses_a_value_not_offered(sp2: Door, seconds: int) -> None:
    idle(sp2)
    m = sp2.mark()
    sp2.ttc_set_limit(seconds)
    assert_refused(sp2, m, f"W TTC limit not sent: {seconds}s is not an allowed value")


@pytest.mark.parametrize("door", ["OPEN", "STOPPED"])
def test_set_refused_unless_the_door_is_closed(sp2: Door, door: str) -> None:
    idle(sp2).sp2_status("OPENING").sp2_status(door)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, f"W TTC limit not sent: the door is {door}")


@pytest.mark.parametrize("door", ["OPENING", "CLOSING"])
def test_set_refused_while_the_door_moves(sp2: Door, door: str) -> None:
    idle(sp2).sp2_status(door)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, f"W TTC limit not sent: the door is {door}")


def test_set_refused_while_a_door_command_waits(sp2: Door) -> None:
    """The door reports closed, but an Open just went out and its release waits: the door is
    about to move, so no limit."""
    idle(sp2)
    sp2.open()
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    sp2.wait(60000)
    assert [t for t in sp2.transmits(m, codes=False) if t.startswith("TTC_")] == []
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: a door command is waiting to go out"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]


@pytest.mark.parametrize(
    ("state", "label"),
    [
        (COUNTING, "Counting"),
        (CLOSING_ALERT, "Closing alert"),
        (TTC_INITIALIZING_ENABLED, "Init (enabled)"),
    ],
)
def test_set_refused_unless_ttc_is_idle(sp2: Door, state: int, label: str) -> None:
    idle(sp2, state)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, f"W TTC limit not sent: TTC state is {label}")


def test_set_refused_while_the_ttc_state_is_unknown(sp2: Door) -> None:
    sp2.sp2_status("CLOSED").ttc_state(UNDECODED).ttc_limit(BEFORE)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, "W TTC limit not sent: TTC state is Unknown")


def test_second_set_refused_while_one_is_in_flight(sp2: Door) -> None:
    idle(sp2)
    sp2.ttc_set_limit(300).wait(200)
    m = sp2.mark()
    sp2.ttc_set_limit(900).wait(100)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: the last TTC request is not finished"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]


def test_set_refused_while_a_hold_request_is_in_flight(sp2: Door) -> None:
    idle(sp2)
    sp2.ttc_hold(True).wait(REPLY_MS)
    m = sp2.mark()
    sp2.ttc_set_limit(300).wait(100)
    assert [t for t in sp2.transmits(m, codes=False) if "LIMIT" in t] == []
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: the last TTC request is not finished"
    ]


def test_hold_refused_while_a_set_is_in_flight(sp2: Door) -> None:
    idle(sp2)
    sp2.ttc_set_limit(300).wait(200)
    m = sp2.mark()
    sp2.ttc_hold(True).wait(100)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("TTC hold", m) == [
        "W TTC hold not sent: the last TTC request is not finished"
    ]
