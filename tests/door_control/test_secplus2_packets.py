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
