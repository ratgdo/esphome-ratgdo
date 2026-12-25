"""Security+ 2.0: what the opener's BATTERY_STATUS packets show as the battery state."""

from __future__ import annotations

import pytest

from .door import BATTERY_REPORT_LAG_MS, BATTERY_SETTLED_MS, Door

NO_BATTERY = 0x01
BATTERY_CONNECTED = 0x02
LOW_BATTERY = 0x03
ON_BATTERY = 0x04
POWER_LOST = 0x05
CHARGING = 0x06
CHARGE_STARTED = 0x07
FULL = 0x08
UNDECODED = 0x09
TOP_UP_MS = (
    70000  # the longest seen: a full battery charges for this long every 30 minutes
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
        pytest.param(FULL, "Full", id="full"),
        pytest.param(BATTERY_CONNECTED, "Battery connected", id="connected"),
        pytest.param(POWER_LOST, "On battery", id="power-lost"),
        pytest.param(ON_BATTERY, "On battery", id="on-battery"),
        pytest.param(LOW_BATTERY, "Low battery", id="low-battery"),
        pytest.param(UNDECODED, "Unknown", id="undecoded"),
    ],
)
def test_a_state_shows_at_once(sp2: Door, value: int, name: str) -> None:
    sp2.battery(value)
    assert shown(sp2) == [name], sp2.trace()


@pytest.mark.parametrize(
    ("value", "label"),
    [
        pytest.param(NO_BATTERY, "No battery", id="no-battery"),
        pytest.param(CHARGING, "Charging", id="charging"),
        pytest.param(CHARGE_STARTED, "Charging", id="charge-started"),
    ],
)
def test_the_log_of_a_state_that_waits_has_its_label(
    sp2: Door, value: int, label: str
) -> None:
    sp2.battery(value)
    assert sp2.log_texts("Battery") == [f"D Battery: {label}, shown if it lasts"]


def test_a_top_up_of_a_full_battery_does_not_show_charging(sp2: Door) -> None:
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING).wait(TOP_UP_MS).battery(FULL).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2, m) == ["Full"], sp2.trace(m)


def test_a_charge_shows_once_it_has_lasted(sp2: Door) -> None:
    """As after a power cut: the opener reports Charging once and then nothing for half an hour."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING).wait(BATTERY_SETTLED_MS - 1)
    assert shown(sp2, m) == [], sp2.trace(m)
    sp2.wait(1)
    assert shown(sp2, m) == ["Charging"], sp2.trace(m)
    sp2.wait(1800000).battery(FULL)
    assert shown(sp2, m) == ["Charging", "Full"], sp2.trace(m)


def test_a_repeated_charging_report_does_not_restart_the_wait(sp2: Door) -> None:
    """A wall control asks for the battery whenever someone walks by, and the opener answers."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING)
    for _ in range(3):
        sp2.wait(BATTERY_SETTLED_MS // 4).battery(CHARGING)
    sp2.wait(BATTERY_SETTLED_MS // 4)
    assert shown(sp2, m) == ["Charging"], sp2.trace(m)


def test_top_ups_one_after_another_do_not_add_up(sp2: Door) -> None:
    sp2.battery(FULL)
    m = sp2.mark()
    for _ in range(4):
        sp2.battery(CHARGING).wait(TOP_UP_MS).battery(FULL).wait(1000)
    assert shown(sp2, m) == ["Full"] * 4, sp2.trace(m)


def test_a_restart_during_a_top_up_does_not_show_charging(sp2: Door) -> None:
    """The first answer after boot is Charging: Unknown stays until it has lasted, or Full comes."""
    sp2.battery(CHARGING).wait(TOP_UP_MS)
    assert shown(sp2) == [], sp2.trace()
    sp2.battery(FULL)
    assert shown(sp2) == ["Full"], sp2.trace()


def test_no_battery_shows_once_it_has_lasted(sp2: Door) -> None:
    sp2.battery(NO_BATTERY).wait(BATTERY_SETTLED_MS - 1)
    assert shown(sp2) == [], sp2.trace()
    sp2.wait(1)
    assert shown(sp2) == ["No battery"], sp2.trace()


def test_a_battery_lost_while_it_charges_shows_no_battery_only(sp2: Door) -> None:
    """The wait for No battery starts over and replaces the one for Charging."""
    sp2.battery(CHARGING).wait(TOP_UP_MS).battery(NO_BATTERY)
    sp2.wait(BATTERY_SETTLED_MS - 1)
    assert shown(sp2) == [], sp2.trace()
    sp2.wait(BATTERY_SETTLED_MS)
    assert shown(sp2) == ["No battery"], sp2.trace()


def test_a_power_cut_with_a_worn_out_battery(sp2: Door) -> None:
    """The packets of an opener whose old battery read Full: low 2 s after the cut, and with the
    power back no battery at first, then a short check of it."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.battery(POWER_LOST).wait(1847).battery(LOW_BATTERY).wait(89182)
    sp2.battery(NO_BATTERY).wait(5503).battery(CHARGE_STARTED).wait(15871)
    sp2.battery(FULL).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2, m) == ["On battery", "Low battery", "Charging", "Full"], (
        sp2.trace(m)
    )


@pytest.mark.parametrize(
    "value",
    [
        pytest.param(ON_BATTERY, id="on-battery"),
        pytest.param(LOW_BATTERY, id="low-battery"),
    ],
)
def test_charging_shows_at_once_after_a_power_cut(sp2: Door, value: int) -> None:
    sp2.battery(FULL).battery(value).wait(140000)
    m = sp2.mark()
    sp2.battery(CHARGE_STARTED)
    assert shown(sp2, m) == ["Charging"], sp2.trace(m)
    sp2.wait(10000).battery(CHARGING).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2, m) == ["Charging"], sp2.trace(m)


def test_a_top_up_after_the_charge_that_followed_a_power_cut_waits(sp2: Door) -> None:
    sp2.battery(POWER_LOST).wait(140000).battery(CHARGING).wait(1800000).battery(FULL)
    m = sp2.mark()
    sp2.battery(CHARGING).wait(TOP_UP_MS).battery(FULL).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2, m) == ["Full"], sp2.trace(m)


def test_a_power_cut_during_the_wait_for_charging(sp2: Door) -> None:
    sp2.battery(FULL).battery(CHARGING).wait(TOP_UP_MS)
    m = sp2.mark()
    sp2.battery(POWER_LOST).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2, m) == ["On battery"], sp2.trace(m)


def test_a_power_cut_with_a_new_battery_not_charged_yet(sp2: Door) -> None:
    sp2.battery(CHARGE_STARTED).wait(BATTERY_SETTLED_MS)
    sp2.battery(POWER_LOST).wait(2216).battery(ON_BATTERY).wait(18433)
    sp2.battery(LOW_BATTERY).wait(2 * BATTERY_SETTLED_MS)
    assert shown(sp2) == ["Charging", "On battery", "On battery", "Low battery"], (
        sp2.trace()
    )


def test_the_start_of_a_charge_and_the_charge_are_one_wait(sp2: Door) -> None:
    sp2.battery(CHARGE_STARTED).wait(TOP_UP_MS).battery(CHARGING)
    sp2.wait(BATTERY_SETTLED_MS - TOP_UP_MS)
    assert shown(sp2) == ["Charging"], sp2.trace()


def test_a_new_battery_is_connected(sp2: Door) -> None:
    """The packets of an opener whose battery was replaced with its power on."""
    sp2.battery(NO_BATTERY).wait(BATTERY_SETTLED_MS)
    sp2.battery(BATTERY_CONNECTED).wait(17850).battery(CHARGE_STARTED)
    sp2.wait(BATTERY_SETTLED_MS)
    assert shown(sp2) == ["No battery", "Battery connected", "Charging"], sp2.trace()


ASKED = "GET_BATTERY nibble=5 byte1=0 byte2=0"


def test_the_power_is_back_but_its_report_was_lost(sp2: Door) -> None:
    """An opener's packets after 3 min on its battery: its one report as the power came back never
    arrived, and On battery stayed."""
    sp2.battery(FULL).battery(POWER_LOST).sp2_status("CLOSED", on_battery=True)
    sp2.wait(10000)
    m = sp2.mark()
    sp2.sp2_status("CLOSED").wait(BATTERY_REPORT_LAG_MS - 1)
    assert sp2.transmits(m, codes=False) == [], sp2.trace(m)
    sp2.wait(1000)
    assert sp2.transmits(m, codes=False) == [ASKED], sp2.trace(m)
    sp2.battery(CHARGING)
    assert shown(sp2, m) == ["Charging"], sp2.trace(m)


def test_the_power_went_out_but_its_report_was_lost(sp2: Door) -> None:
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.sp2_status("CLOSED", on_battery=True).wait(BATTERY_REPORT_LAG_MS + 1000)
    assert sp2.transmits(m, codes=False) == [ASKED], sp2.trace(m)


@pytest.mark.parametrize(
    ("value", "on_battery"),
    [
        pytest.param(FULL, False, id="full"),
        pytest.param(CHARGING, False, id="charging"),
        pytest.param(NO_BATTERY, False, id="no-battery"),
        pytest.param(POWER_LOST, True, id="power-lost"),
        pytest.param(ON_BATTERY, True, id="on-battery"),
        pytest.param(LOW_BATTERY, True, id="low-battery"),
    ],
)
def test_a_status_that_agrees_asks_nothing(
    sp2: Door, value: int, on_battery: bool
) -> None:
    sp2.battery(value)
    m = sp2.mark()
    sp2.sp2_status("CLOSED", on_battery=on_battery).wait(10000)
    assert sp2.transmits(m, codes=False) == [], sp2.trace(m)


def test_a_power_cut_and_its_end_reported_after_the_status_ask_nothing(
    sp2: Door,
) -> None:
    """The usual order: the opener's own report follows its STATUS within 0.3 s."""
    sp2.battery(FULL)
    m = sp2.mark()
    sp2.sp2_status("CLOSED", on_battery=True).wait(300).battery(POWER_LOST).wait(10000)
    sp2.sp2_status("CLOSED").wait(300).battery(CHARGE_STARTED).wait(10000)
    assert sp2.transmits(m, codes=False) == [], sp2.trace(m)


def test_an_opener_that_does_not_answer_is_asked_once_a_status(sp2: Door) -> None:
    sp2.battery(ON_BATTERY)
    m = sp2.mark()
    sp2.sp2_status("CLOSED").wait(60000)
    assert sp2.transmits(m, codes=False) == [ASKED], sp2.trace(m)
