"""A config with the hub and no entities still compiles."""

from __future__ import annotations

import ctypes

import pytest

from .firmware import HUB_YAML

YAML = HUB_YAML


def test_a_hub_without_entities_asks_the_opener(
    firmware: ctypes.CDLL,
) -> None:
    firmware.fw_run(2000)
    assert firmware.fw_sent(ctypes.create_string_buffer(256), 256) > 0


def test_a_subscriber_for_a_value_no_entity_shows_is_reported(
    firmware: ctypes.CDLL, capfd: pytest.CaptureFixture[str]
) -> None:
    firmware.subscribe_to_unobserved()
    firmware.fw_run(100)
    assert "has no room for a subscriber" in capfd.readouterr().out


def test_a_restart_before_the_setup_leaves_the_line_alone(
    firmware: ctypes.CDLL,
) -> None:
    firmware.shut_down_before_setup()
    assert not firmware.fw_line_released()
