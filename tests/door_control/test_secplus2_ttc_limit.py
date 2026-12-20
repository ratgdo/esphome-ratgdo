"""Security+ 2.0 auto close limit and countdown with the real Secplus2Door: the limit and
countdown sensors, the "Auto close time" select, which shows the option nearest the opener's
limit, and the guarded set, which sends only the select's times, only with the door closed and
still and TTC idle, one request at a time, and reads the limit back without ever resending."""

from __future__ import annotations

import pytest

from components.ratgdo.select import TTC_LIMIT_MINUTES, TTC_LIMIT_OPTIONS

from .door import (
    OPEN,
    TTC_CLOSING_ALERT as CLOSING_ALERT,
    TTC_COUNTDOWN_QUERY_PACKET as COUNTDOWN_QUERY,
    TTC_DISABLE_PACKET as DISABLE,
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_INITIALIZING_DISABLED as INIT_DISABLED,
    TTC_INITIALIZING_ENABLED,
    TTC_LIMIT_QUERY_PACKET as LIMIT_QUERY,
    TTC_QUERY_PACKET as STATE_QUERY,
    TTC_REPLY_MS as REPLY_MS,
    TTC_UNDECODED as UNDECODED,
    Door,
    press_packet,
    queue_ttc,
    release_packet,
    ttc_names,
    ttc_packets,
    ttc_published as published,
    ttc_report,
)

# The limit the opener reports before each request: 10 minutes
BEFORE = 600
# A limit request reads the limit back this long after its packet went out
CONFIRM_MS = 1500
# Packets go out at least this far apart (Secplus2Door::TX_MIN_GAP_MS)
GAP_MS = 150


def set_packet(seconds: int) -> str:
    return f"TTC_SET_LIMIT nibble=1 byte1={seconds >> 8} byte2={seconds & 0xFF}"


def idle(door: Door, state: int = READY, limit: int = BEFORE) -> Door:
    """The door closed and still, TTC in this state with this limit."""
    return ttc_report(door.sp2_status("CLOSED"), state).ttc_limit(limit)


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
        "1 min",
        "5 min",
        "10 min",
        "15 min",
        "20 min",
        "30 min",
        "60 min",
        "90 min",
    ]


@pytest.mark.parametrize(
    ("seconds", "minutes"),
    [
        pytest.param(60, 1, id="exact-1"),
        pytest.param(300, 5, id="exact-5"),
        pytest.param(3600, 60, id="exact-60"),
        pytest.param(5400, 90, id="exact-90"),
        # Set at a wall control, not offered by the select: the nearest time
        pytest.param(420, 5, id="custom-7min"),
        pytest.param(3000, 60, id="custom-50min"),
        pytest.param(20, 1, id="custom-under-a-minute"),  # still on, so not Off
        pytest.param(10800, 90, id="custom-3h"),
        # As near one time as the next: the shorter
        pytest.param(2700, 30, id="tie-45min"),
        pytest.param(180, 1, id="tie-3min"),
        pytest.param(4500, 60, id="tie-75min"),
    ],
)
def test_limit_shows_the_nearest_option(sp2: Door, seconds: int, minutes: int) -> None:
    """A TTC_LIMIT: the sensor shows the seconds exactly, the select the nearest time, and
    nothing is sent."""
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


def test_init_disabled_shows_off(sp2: Door) -> None:
    """Init (disabled) after an opener reboot is off too, whatever limit the opener keeps."""
    sp2.ttc_state(READY).ttc_limit(BEFORE)
    m = sp2.mark()
    sp2.ttc_state(INIT_DISABLED)
    assert published(sp2, m) == ["ttc Init (disabled)", "select 0"]


def test_disabled_with_the_limit_unknown_shows_off(sp2: Door) -> None:
    m = sp2.mark()
    sp2.ttc_state(DISABLED)
    assert published(sp2, m) == ["ttc Disabled", "select 0"]


def test_limit_before_any_state_shows_no_time(sp2: Door) -> None:
    """The limit alone does not say auto close is on: no time until the state is known."""
    m = sp2.mark()
    sp2.ttc_limit(BEFORE)
    assert published(sp2, m) == [f"limit {BEFORE}"]
    m = sp2.mark()
    sp2.ttc_state(READY)
    assert published(sp2, m)[-1] == "select 10"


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
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_countdown(180).wait(60000).ttc_countdown(120)
    assert published(sp2, m) == ["countdown 180", "countdown 120"]
    assert sp2.transmits(m) == []


def test_counting_asks_for_an_unknown_countdown(sp2: Door) -> None:
    """Counting with no countdown known (it was read before the state, or never): ask once
    rather than wait up to a minute for the opener's next broadcast."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_state(COUNTING).wait(REPLY_MS).ttc_countdown(240).wait(60000)
    sp2.ttc_state(COUNTING).wait(1000)
    assert sp2.transmits(m, codes=False) == [COUNTDOWN_QUERY]
    assert published(sp2, m) == ["ttc Counting", "countdown 240"]


def test_countdown_before_counting_is_counting_starting(sp2: Door) -> None:
    """The opener sends its first countdown about 0.2 s before it reports Counting: shown at
    once, with no warning and no query, and the Counting report then asks for nothing."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_countdown(300).wait(200).ttc_state(COUNTING).wait(1000)
    assert published(sp2, m) == ["countdown 300", "ttc Counting"]
    assert sp2.log_texts(" TTC ", m) == []
    assert sp2.transmits(m) == []


def test_countdown_unknown_once_counting_ends(sp2: Door) -> None:
    sp2.ttc_state(COUNTING).ttc_countdown(240)
    m = sp2.mark()
    sp2.ttc_state(HOLDING)
    assert published(sp2, m) == ["ttc Holding", "countdown -1"]


def test_countdown_while_holding_queries_the_state(sp2: Door) -> None:
    """The opener does not count while holding: the state shown is stale. Warn and ask, without
    setting the state or showing the countdown."""
    ttc_report(sp2, HOLDING)
    m = sp2.mark()
    sp2.ttc_countdown(240).wait(1000)
    assert sp2.log_texts(" TTC ", m) == [
        "W TTC countdown 240s while the state is Holding: querying the state"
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


@pytest.mark.parametrize("state", [READY, DISABLED])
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


def test_set_from_disabled_not_confirmed_by_init_disabled(sp2: Door) -> None:
    """Init (disabled) is auto close still off: a time is not confirmed by it."""
    idle(sp2, DISABLED)
    m = sp2.mark()
    set_and_read_back(sp2, 300, 300).wait(REPLY_MS).ttc_state(INIT_DISABLED).wait(60000)
    assert sp2.log_texts("not confirmed", m) == [
        "W TTC limit 300s not confirmed: the opener reports TTC Init (disabled)"
    ]
    assert published(sp2, m)[-1] == "select 0"


def test_set_from_init_disabled_needs_ttc_back_on(sp2: Door) -> None:
    """A matching limit read back while Init (disabled) is cached reads the state next."""
    idle(sp2, INIT_DISABLED)
    m, t0 = sp2.mark(), sp2.now
    set_and_read_back(sp2, 300, 300).wait(60000)
    assert ttc_packets(sp2, m, t0)[:3] == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
        f"{CONFIRM_MS + GAP_MS} {STATE_QUERY}",
    ]
    assert "D TTC limit 300s read back; reading the TTC state" in sp2.log_texts(
        " TTC limit", m
    )


def test_off_confirmed_by_init_disabled(sp2: Door) -> None:
    idle(sp2)
    m = sp2.mark()
    sp2.ttc_set_limit(0).wait(CONFIRM_MS + REPLY_MS).ttc_state(INIT_DISABLED).wait(
        60000
    )
    assert sp2.log_texts(" TTC limit", m)[-1] == "D TTC limit 0s confirmed"


def test_limit_read_again_when_ttc_comes_back_on_from_init_disabled(sp2: Door) -> None:
    sp2.ttc_state(INIT_DISABLED).ttc_limit(BEFORE)
    m = sp2.mark()
    sp2.ttc_state(READY).wait(1000)
    assert sp2.transmits(m, codes=False) == [LIMIT_QUERY]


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


@pytest.mark.parametrize(
    ("before", "door"),
    [
        ("OPENING", "OPEN"),
        ("OPENING", "STOPPED"),
        ("CLOSED", "OPENING"),
        ("CLOSED", "CLOSING"),
    ],
)
def test_set_refused_unless_the_door_is_closed_and_still(
    sp2: Door, before: str, door: str
) -> None:
    idle(sp2).sp2_status(before).sp2_status(door)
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
    assert ttc_names(sp2, m) == []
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
    """Refused, and with the state unknown the select shows no time to go back to."""
    idle(sp2, UNDECODED)
    m = sp2.mark()
    sp2.ttc_set_limit(300).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: TTC state is Unknown"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}"]


def test_set_refused_while_the_motor_runs(sp2: Door) -> None:
    """MOTOR_ON from a move started elsewhere, its status report not here yet. Not every opener
    sends it, so it only adds to the door check."""
    idle(sp2).sp2_motor_on()
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, "W TTC limit not sent: the motor is running")


def test_set_refused_while_holding(sp2: Door) -> None:
    """A limit sent while holding releases the hold on the opener (seen on hardware)."""
    idle(sp2, HOLDING)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, "W TTC limit not sent: release the hold first")


def test_set_refused_once_an_open_went_out(sp2: Door) -> None:
    """The Open's press and release went out but the opener has not reported yet: the door is
    taken as opening."""
    idle(sp2)
    sp2.open().wait(500)
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert_refused(sp2, m, "W TTC limit not sent: the door is OPENING")


# Checked again just before the limit goes out: a door command can overtake it in the queue, and
# the TTC state can change while it waits. Only the limit is dropped; nothing is resent


def test_queued_set_dropped_when_an_open_goes_out_first(sp2: Door) -> None:
    idle(sp2).line_busy()
    m = sp2.mark()
    sp2.ttc_set_limit(300).open().line_busy(False).wait(60000)
    assert sp2.transmits(m, codes=False) == [press_packet(OPEN), release_packet(OPEN)]
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: the door is OPENING"
    ]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]


def test_queued_set_dropped_when_the_motor_starts(sp2: Door) -> None:
    idle(sp2).line_busy()
    m = sp2.mark()
    sp2.ttc_set_limit(300).sp2_motor_on().line_busy(False).wait(60000)
    assert sp2.transmits(m) == []
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: the motor is running"
    ]


def test_dropped_set_leaves_no_busy_line_behind(sp2: Door) -> None:
    """A set that waited on a busy line and is then dropped empties the queue: the next packet,
    long after, survives one collision instead of being flushed as a 10 s stuck line."""
    idle(sp2).line_busy()
    # The countdown first, so Counting queues no countdown query: the set is all that is queued
    sp2.ttc_set_limit(300).wait(100).ttc_countdown(600).ttc_state(COUNTING).wait(15000)
    m = sp2.mark()
    # Not a door command: DoorControl clears the busy line itself before queuing one
    sp2.ttc_hold(True).wait(50).line_busy(False).wait(100)
    assert sp2.transmits(m, codes=False) == [STATE_QUERY]
    assert sp2.log_texts("Line busy", m) == []


def test_queued_set_dropped_when_counting_starts(sp2: Door) -> None:
    idle(sp2).line_busy()
    m = sp2.mark()
    sp2.ttc_set_limit(300).ttc_state(COUNTING).line_busy(False).wait(60000)
    assert set_packet(300) not in sp2.transmits(m, codes=False)
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: TTC state is Counting"
    ]
    assert published(sp2, m)[-2:] == [f"limit {BEFORE}", "select 10"]


def test_queued_off_dropped_when_counting_starts(sp2: Door) -> None:
    idle(sp2).line_busy()
    m = sp2.mark()
    sp2.ttc_set_limit(0).ttc_state(COUNTING).line_busy(False).wait(60000)
    assert DISABLE not in sp2.transmits(m, codes=False)
    assert sp2.log_texts("TTC limit not sent", m) == [
        "W TTC limit not sent: TTC state is Counting"
    ]


def test_other_limit_query_does_not_confirm_early(sp2: Door) -> None:
    """A limit query someone else queued right behind the set (here, a wall control's set seen on
    the line) goes out first; its reply is shown but decides nothing. Only the read-back,
    CONFIRM_MS after the set, does."""
    idle(sp2)
    m, t0 = sp2.mark(), sp2.now
    sp2.ttc_set_limit(300).ttc_set_limit_seen(600).wait(150 + REPLY_MS).ttc_limit(600)
    assert sp2.log_texts(" TTC limit", m) == [
        "D Set TTC limit: 300s",
        "D TTC limit set to 600s by another device",
    ]
    sp2.wait(CONFIRM_MS - 150).ttc_limit(300).wait(60000)
    assert ttc_packets(sp2, m, t0) == [
        f"0 {set_packet(300)}",
        f"150 {LIMIT_QUERY}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
    ]
    assert sp2.log_texts(" TTC limit", m)[-1] == "D TTC limit 300s confirmed"


def test_set_refused_while_the_queue_is_full(sp2: Door) -> None:
    """A limit dropped by a full queue would leave the request waiting for it: refuse instead."""
    idle(sp2).line_busy()
    queue_ttc(sp2, range(sp2.queue_size))
    m = sp2.mark()
    sp2.ttc_set_limit(300)
    assert sp2.log_texts("too full", m) == ["W Queue too full for 1 commands"]
    assert published(sp2, m) == [f"limit {BEFORE}", "select 10"]
    sp2.free_line(5000)
    assert set_packet(300) not in sp2.transmits(m, codes=False)
    assert sp2.log_texts("Set TTC limit", m) == []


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
    assert [t for t in ttc_names(sp2, m) if "LIMIT" in t] == []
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


def test_state_report_leaves_an_unchanged_select_alone(sp2: Door) -> None:
    """Counting shows the same time as Ready: the select is not published again."""
    idle(sp2)
    m = sp2.mark()
    sp2.ttc_countdown(600).ttc_state(COUNTING)
    assert "select 10" not in published(sp2, m)


def test_limit_read_back_without_ttc_values(sp2_no_ttc_values: Door) -> None:
    """The select's own read-back goes out whatever shows the limit."""
    door = sp2_no_ttc_values
    idle(door)
    m, t0 = door.mark(), door.now
    door.ttc_set_limit(300).wait(CONFIRM_MS + REPLY_MS).ttc_limit(300).wait(60000)
    assert ttc_packets(door, m, t0) == [
        f"0 {set_packet(300)}",
        f"{CONFIRM_MS} {LIMIT_QUERY}",
    ]
    assert door.log_texts(" TTC limit", m)[-1] == "D TTC limit 300s confirmed"
