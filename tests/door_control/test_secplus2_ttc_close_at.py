"""Security+ 2.0 "Auto close at" text sensor with the real Secplus2Door and TtcCloseAt: when the
opener will close, as the time component's clock plus the opener's countdown, in ISO 8601 UTC
for Home Assistant's timestamp device class. Republished only when a countdown broadcast moves it
by more than RESYNC_S, and unknown (an empty text) once counting ends."""

from __future__ import annotations

from datetime import UTC, datetime

import pytest

from .door import (
    TTC_CLOSING_ALERT as CLOSING_ALERT,
    TTC_DISABLED as DISABLED,
    TTC_ENABLED_COUNTING as COUNTING,
    TTC_ENABLED_HOLDING as HOLDING,
    TTC_ENABLED_READY as READY,
    Door,
    ttc_report,
)

# 2026-12-20T21:40:13Z
NOW = int(datetime(2026, 12, 20, 21, 40, 13, tzinfo=UTC).timestamp())
# TtcCloseAt::RESYNC_S
RESYNC_S = 2
# The opener's countdown broadcasts come about this far apart
BROADCAST_MS = 63000


def iso(epoch: int) -> str:
    return datetime.fromtimestamp(epoch, UTC).isoformat()


def close_at(door: Door, mark: int) -> list[str]:
    return [p for p in door.published(mark) if p.startswith("close_at ")]


def counting_start(door: Door) -> Door:
    """The clock set, TTC Ready (a second passes), then a 600 s countdown and Counting."""
    ttc_report(door.set_clock(NOW), READY)
    return door.ttc_countdown(600).wait(200).ttc_state(COUNTING)


def test_counting_start_publishes_the_close_time(sp2: Door) -> None:
    ttc_report(sp2.set_clock(NOW), READY)  # a second passes
    m = sp2.mark()
    sp2.ttc_countdown(600)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 1 + 600)}"]


@pytest.mark.parametrize("off_by", [-RESYNC_S, 0, RESYNC_S])
def test_broadcast_within_resync_publishes_nothing(sp2: Door, off_by: int) -> None:
    counting_start(sp2)
    m = sp2.mark()
    sp2.wait(BROADCAST_MS - 200).ttc_countdown(600 - BROADCAST_MS // 1000 + off_by)
    assert close_at(sp2, m) == []


@pytest.mark.parametrize("off_by", [-RESYNC_S - 1, RESYNC_S + 1])
def test_broadcast_that_drifted_republishes(sp2: Door, off_by: int) -> None:
    counting_start(sp2)
    m = sp2.mark()
    sp2.wait(BROADCAST_MS - 200).ttc_countdown(600 - BROADCAST_MS // 1000 + off_by)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 1 + 600 + off_by)}"]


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
    sp2.set_clock(NOW).wait(BROADCAST_MS).ttc_countdown(537)
    assert close_at(sp2, m) == [f"close_at {iso(NOW + 63 + 537)}"]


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
    ttc_report(sp2.set_clock(epoch - 60 - 1), READY)  # a second passes
    m = sp2.mark()
    sp2.ttc_countdown(60)
    assert close_at(sp2, m) == [f"close_at {when.isoformat()}"]
