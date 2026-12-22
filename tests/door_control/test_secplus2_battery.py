"""Security+ 2.0: what the opener's BATTERY_STATUS packets show as the battery state."""

from __future__ import annotations

import pytest

from .door import BATTERY_CHARGING_SHOWN_MS, Door

NO_BATTERY = 0x01
UNDECODED = 0x02
CHARGING = 0x06
FULL = 0x08
TOP_UP_MS = (
    21000  # the longest seen: a full battery charges for this long every 10 minutes
)


def shown(door: Door, mark: int = 0) -> list[str]:
    """The battery states shown, in order."""
    return [
        e.text.removeprefix("battery ")
        for e in door.since(mark, "received")
        if e.text.startswith("battery ")
    ]


@pytest.mark.parametrize(
    ("value", "name"),
    [
        pytest.param(NO_BATTERY, "NO_BATTERY", id="no-battery"),
        pytest.param(FULL, "FULL", id="full"),
        pytest.param(UNDECODED, "UNKNOWN", id="undecoded"),
    ],
)
def test_a_state_other_than_charging_shows_at_once(
    sp2: Door, value: int, name: str
) -> None:
    sp2.battery(value)
    assert shown(sp2) == [name], sp2.trace()


def test_a_top_up_of_a_full_battery_does_not_show_charging(sp2: Door) -> None:
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING).wait(TOP_UP_MS).battery(FULL).wait(
        2 * BATTERY_CHARGING_SHOWN_MS
    )
    assert shown(sp2, m) == ["FULL"], sp2.trace(m)


def test_a_charge_shows_once_it_has_lasted(sp2: Door) -> None:
    """As after a power cut: the opener reports Charging once and then nothing for half an hour."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING).wait(BATTERY_CHARGING_SHOWN_MS - 1)
    assert shown(sp2, m) == [], sp2.trace(m)
    sp2.wait(1)
    assert shown(sp2, m) == ["CHARGING"], sp2.trace(m)
    sp2.wait(1800000).battery(FULL)
    assert shown(sp2, m) == ["CHARGING", "FULL"], sp2.trace(m)


def test_a_repeated_charging_report_does_not_restart_the_wait(sp2: Door) -> None:
    """A wall control asks for the battery whenever someone walks by, and the opener answers."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING)
    for _ in range(3):
        sp2.wait(BATTERY_CHARGING_SHOWN_MS // 4).battery(CHARGING)
    sp2.wait(BATTERY_CHARGING_SHOWN_MS // 4)
    assert shown(sp2, m) == ["CHARGING"], sp2.trace(m)


def test_top_ups_one_after_another_do_not_add_up(sp2: Door) -> None:
    sp2.battery(FULL)
    m = sp2.mark()
    for _ in range(4):
        sp2.battery(CHARGING).wait(TOP_UP_MS).battery(FULL).wait(1000)
    assert shown(sp2, m) == ["FULL"] * 4, sp2.trace(m)


def test_a_restart_during_a_top_up_does_not_show_charging(sp2: Door) -> None:
    """The first answer after boot is Charging: Unknown stays until it has lasted, or Full comes."""
    sp2.battery(CHARGING).wait(TOP_UP_MS)
    assert shown(sp2) == [], sp2.trace()
    sp2.battery(FULL)
    assert shown(sp2) == ["FULL"], sp2.trace()


def test_a_battery_lost_while_it_charges_does_not_show_charging(sp2: Door) -> None:
    sp2.battery(CHARGING).wait(TOP_UP_MS).battery(NO_BATTERY).wait(
        2 * BATTERY_CHARGING_SHOWN_MS
    )
    assert shown(sp2) == ["NO_BATTERY"], sp2.trace()
