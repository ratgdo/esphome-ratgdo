"""A config with the hub and no entities still compiles."""

from __future__ import annotations

import ctypes

import pytest

YAML = """
ratgdo:
  id: hub
  protocol: secplusv2
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
"""


def test_a_hub_without_entities_asks_the_opener(
    firmware: ctypes.CDLL,
) -> None:
    firmware.fw_run(2000)
    assert firmware.fw_sent(ctypes.create_string_buffer(256), 256) > 0


@pytest.mark.parametrize(
    ("mistake", "reported"),
    [
        ("subscribe_to_unobserved", "has no room for a subscriber"),
        ("subscribe_twice", "already has a subscriber"),
    ],
)
def test_a_wrong_subscription_is_reported(
    firmware: ctypes.CDLL,
    capfd: pytest.CaptureFixture[str],
    mistake: str,
    reported: str,
) -> None:
    getattr(firmware, mistake)()
    firmware.fw_run(100)
    assert reported in capfd.readouterr().out
