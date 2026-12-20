"""Security+ 2.0 "Auto close at" text sensor with the real Secplus2Door and TtcCloseAt: when the
opener will close, as the time component's clock plus the opener's countdown, in ISO 8601 UTC
for Home Assistant's timestamp device class. Republished only when a countdown broadcast moves it
by more than RESYNC_S, and unknown (an empty text) once counting ends."""

from __future__ import annotations

from datetime import UTC, datetime

import pytest

from .door import (
    TTC_CLOSE_AT_RESYNC_S as RESYNC_S,
    TTC_CLOSING_ALERT as CLOSING_ALERT,
    TTC_COUNT_S_DEN as COUNT_S_DEN,
    TTC_COUNT_S_NUM as COUNT_S_NUM,
    TTC_COUNTDOWN_QUERY_PACKET as COUNTDOWN_QUERY,
    TTC_COUNTING_CHECK_MS as COUNTING_CHECK_MS,
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    TTC_INITIALIZING_DISABLED as INIT_DISABLED,
    TTC_INITIALIZING_ENABLED as INIT_ENABLED,
    TTC_REPLY_MS as REPLY_MS,
    Door,
    ttc_report,
)

# 2026-12-20T21:40:13Z
NOW = int(datetime(2026, 12, 20, 21, 40, 13, tzinfo=UTC).timestamp())
# The opener's countdown broadcasts, as one counted down 5 minutes on the bench: count and
# seconds after the first (12:23:09 to 12:28:26 HST); its "minute" is about 63.5 s
MEASURED_5_MIN = [(300, 0), (240, 63), (180, 126), (120, 190), (60, 253), (0, 317)]


def seconds(counts: int) -> int:
    """The opener's counts in seconds, rounded, as TtcCloseAt takes them."""
    return (counts * COUNT_S_NUM + COUNT_S_DEN // 2) // COUNT_S_DEN


def iso(epoch: int) -> str:
    return datetime.fromtimestamp(epoch, UTC).isoformat()


def close_at(door: Door, mark: int) -> list[str]:
    return [p for p in door.published(mark) if p.startswith("close_at ")]


def counting_start(door: Door) -> Door:
    """The clock set, TTC Ready (a second passes), then a 600 count and Counting."""
    ttc_report(door.set_clock(NOW), READY)
    return door.ttc_countdown(600).wait(200).ttc_state(COUNTING)


def test_counting_start_publishes_the_close_time(sp2: Door) -> None:
    ttc_report(sp2.set_clock(NOW), READY)  # a second passes
    m = sp2.mark()
    sp2.ttc_countdown(600)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 1 + 635)}"]


def test_lost_counting_report_publishes_counting_and_the_close_time(sp2: Door) -> None:
    """The opener's Counting report lost on the line: the countdown alone shows Counting and the
    close time, the next broadcast republishes neither, and leaving Counting clears it."""
    ttc_report(sp2.set_clock(NOW), READY)  # a second passes
    m = sp2.mark()
    sp2.ttc_countdown(600)
    assert sp2.published(m) == [
        "ttc Counting",
        "countdown 600",
        f"close_at {iso(NOW + 1 + 635)}",
    ]
    m = sp2.mark()
    sp2.wait(63500).ttc_countdown(540)
    assert sp2.published(m) == ["countdown 540"]
    m = sp2.mark()
    sp2.ttc_state(READY)
    assert sp2.published(m) == ["ttc Ready", "countdown -1", "close_at unknown"]


def test_measured_countdown_publishes_once_and_on_time(sp2: Door) -> None:
    """The first value is within RESYNC_S of when the count reached 0, and no broadcast after it
    moves it by more."""
    # A second passes: the first broadcast comes at NOW
    ttc_report(sp2.set_clock(NOW - 1), READY)
    m = sp2.mark()
    t0 = sp2.now
    sp2.ttc_countdown(300).wait(200).ttc_state(COUNTING)
    for count, at in MEASURED_5_MIN[1:]:
        sp2.wait(t0 + at * 1000 - sp2.now).ttc_countdown(count)
    published = close_at(sp2, m)
    assert len(published) == 1
    shown = datetime.fromisoformat(published[0].removeprefix("close_at ")).timestamp()
    assert abs(shown - (NOW + 317)) <= RESYNC_S


def test_one_minute_count_closes_about_63_s_later(sp2: Door) -> None:
    """The bench's 1 minute auto close reached 0 63 s after its count of 60."""
    ttc_report(sp2.set_clock(NOW - 1), READY)
    m = sp2.mark()
    sp2.ttc_countdown(60)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 64)}"]


@pytest.mark.parametrize("off_by", [-RESYNC_S - 1, RESYNC_S + 1])
def test_broadcast_that_drifted_republishes(sp2: Door, off_by: int) -> None:
    """A broadcast whose count puts the close more than RESYNC_S from the time shown."""
    counting_start(sp2)
    m = sp2.mark()
    sp2.wait(63500 - 200).ttc_countdown(540 + off_by)
    # The clock read 63 s on (whole seconds) after NOW + 1
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 1 + 63 + seconds(540 + off_by))}"]


@pytest.mark.parametrize("state", [READY, HOLDING, DISABLED, CLOSING_ALERT])
def test_leaving_counting_publishes_unknown(sp2: Door, state: int) -> None:
    counting_start(sp2)
    m = sp2.mark()
    sp2.ttc_state(state)
    assert close_at(sp2, m) == ["close_at unknown"]


def test_no_clock_publishes_nothing(sp2: Door) -> None:
    m = sp2.mark()
    ttc_report(sp2, READY)
    sp2.ttc_countdown(600).wait(200).ttc_state(COUNTING).wait(1000).ttc_state(READY)
    assert close_at(sp2, m) == []


def test_clock_set_while_counting_publishes_on_the_next_broadcast(sp2: Door) -> None:
    ttc_report(sp2, READY)
    sp2.ttc_countdown(600).wait(200).ttc_state(COUNTING)
    m = sp2.mark()
    sp2.set_clock(NOW).wait(63000).ttc_countdown(540)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 63 + seconds(540))}"]


@pytest.mark.parametrize(
    "when",
    [
        datetime(2028, 2, 29, 23, 59, 30, tzinfo=UTC),  # a leap day
        datetime(2026, 12, 31, 23, 59, 59, tzinfo=UTC),  # the year's last second
        datetime(2100, 3, 1, 0, 0, 0, tzinfo=UTC),  # 2100 has no leap day
        datetime(2106, 2, 7, 6, 0, 0, tzinfo=UTC),  # near the end of uint32 seconds
    ],
)
def test_close_time_format(sp2: Door, when: datetime) -> None:
    """Exactly Python's isoformat() of the UTC time, e.g. 2026-12-20T21:50:13+00:00."""
    epoch = int(when.timestamp())
    ttc_report(sp2.set_clock(epoch - 64 - 1), READY)  # a second passes
    m = sp2.mark()
    sp2.ttc_countdown(60)  # 64 s
    assert close_at(sp2, m) == [f"close_at {when.isoformat()}"]


# The countdown "Auto close at" is computed from, as the hub holds it ("publish countdown")


def test_countdown_published_while_counting(sp2: Door) -> None:
    ttc_report(sp2, COUNTING)
    m = sp2.mark()
    sp2.ttc_countdown(180).wait(60000).ttc_countdown(120)
    assert sp2.published(m) == ["countdown 180", "countdown 120"]
    assert sp2.transmits(m) == []


def test_counting_asks_for_an_unknown_countdown(sp2: Door) -> None:
    """Counting with no countdown known (it was read before the state, or never): ask once
    rather than wait up to a minute for the opener's next broadcast."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_state(COUNTING).wait(REPLY_MS).ttc_countdown(240).wait(60000)
    sp2.ttc_state(COUNTING).wait(1000)
    assert sp2.transmits(m, codes=False) == [COUNTDOWN_QUERY]
    assert sp2.published(m) == ["ttc Counting", "countdown 240"]


def test_countdown_before_counting_is_counting_starting(sp2: Door) -> None:
    """The opener sends its first countdown about 0.2 s before it reports Counting: Counting and
    the countdown shown at once, with no warning and no query, and the Counting report then
    changes and asks for nothing."""
    ttc_report(sp2, READY)
    m = sp2.mark()
    sp2.ttc_countdown(300).wait(200).ttc_state(COUNTING).wait(1000)
    assert sp2.published(m) == ["ttc Counting", "countdown 300"]
    assert sp2.log_texts(" TTC ", m) == []
    assert sp2.transmits(m) == []


def test_countdown_unknown_once_counting_ends(sp2: Door) -> None:
    sp2.ttc_state(COUNTING).ttc_countdown(240)
    m = sp2.mark()
    sp2.ttc_state(HOLDING)
    assert sp2.published(m) == ["ttc Holding", "countdown -1"]


def test_countdown_while_holding_is_counting_starting(sp2: Door) -> None:
    """The opener does not count while holding, so the hold ended (a wall control released it):
    Counting and the countdown are shown as when Ready, with no warning and no state query, which
    would go out just before the opener's own check (the read-back of Counting comes later)."""
    ttc_report(sp2, HOLDING)
    m = sp2.mark()
    sp2.ttc_countdown(240).wait(COUNTING_CHECK_MS - 1)
    assert sp2.log_texts(" TTC ", m) == []
    assert sp2.transmits(m) == []
    assert sp2.published(m) == ["ttc Counting", "countdown 240"]


def test_countdown_zero_while_ready_is_ignored(sp2: Door) -> None:
    """A zero countdown says nothing is counting: no warning and no query."""
    sp2.ttc_state(READY)
    m = sp2.mark()
    sp2.ttc_countdown(0).wait(1000)
    assert sp2.log_texts(" TTC ", m) == [
        "D TTC countdown 0s ignored: the state is Ready"
    ]
    assert sp2.transmits(m) == []
    assert sp2.published(m) == []


# TtcState Unknown
UNKNOWN = 0x00
# The countdowns ttc_countdown_shown() takes, by state; none in the others
SHOWN = {COUNTING: (0, 60), READY: (60,), HOLDING: (60,)}


@pytest.mark.parametrize("seconds", [0, 60])
@pytest.mark.parametrize(
    "state",
    [
        COUNTING,
        READY,
        HOLDING,
        DISABLED,
        CLOSING_ALERT,
        INIT_ENABLED,
        INIT_DISABLED,
        UNKNOWN,
    ],
)
def test_countdown_shown_rule(sp2: Door, state: int, seconds: int) -> None:
    """Any countdown while Counting, a nonzero one while Ready or Holding (counting starting)."""
    assert bool(sp2.lib.dc_ttc_countdown_shown(state, seconds)) == (
        seconds in SHOWN.get(state, ())
    )
