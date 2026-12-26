"""Security+ 2.0: what the hub is told for a packet, by its type (Secplus2Door::handle_command_())."""

from __future__ import annotations

import pytest

from .door import DOOR_ACTION, GET_OPENINGS, LIGHT, MOTION, MOTOR_ON, Door


@pytest.mark.parametrize(
    ("packet", "report"),
    [
        pytest.param((LIGHT, 0), "light action OFF", id="light-off"),
        pytest.param((LIGHT, 1), "light action ON", id="light-on"),
        pytest.param((LIGHT, 2), "light action TOGGLE", id="light-toggle"),
        pytest.param((MOTOR_ON,), "motor ON", id="motor-on"),
        pytest.param((MOTION,), "motion DETECTED", id="motion"),
        # byte1 is 1 for a press, its nibble the DoorAction
        pytest.param((DOOR_ACTION, 2, 1, 1), "button PRESSED", id="press"),
        pytest.param((DOOR_ACTION, 2, 0, 1), "button RELEASED", id="release"),
    ],
)
def test_a_packet_is_reported(sp2: Door, packet: tuple[int, ...], report: str) -> None:
    sp2.sp2_arrive(*packet)
    assert [e.text for e in sp2.since(kind="received")] == [report]


def test_a_packet_meant_for_the_opener_reports_nothing(sp2: Door) -> None:
    sp2.sp2_arrive(GET_OPENINGS)
    assert not sp2.since(), sp2.trace()


@pytest.mark.parametrize(
    ("idle", "late"),
    [(60_000, 0), (65_536, 150), (65_600, 86), (65_700, 0), (131_072, 150)],
)
def test_a_packet_after_a_long_idle_time_goes_out(
    sp2: Door, idle: int, late: int
) -> None:
    """The time of the last packet is kept in 16 bits, which wrap after 65.5 s: a packet sent just
    then takes the last one for a recent one, and waits out the 150 ms between two packets."""
    sp2.light(True).wait(idle)
    m, start = sp2.mark(), sp2.now
    sp2.light(False).wait(1000)
    assert sp2.timed_transmits(m, codes=False, start=start) == [
        f"{late} LIGHT nibble=0 byte1=0 byte2=0"
    ]
