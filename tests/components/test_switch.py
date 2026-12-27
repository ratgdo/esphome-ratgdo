"""Tests for the switch platform's pin: the LED needs one, Encoder Reverse has none."""

from pathlib import Path

import esphome.config_validation as cv
import pytest

from components.ratgdo.switch import CONFIG_SCHEMA

from .conftest import ENCODER_YAML, HUB_YAML, generate_cpp


def test_led_without_a_pin_is_rejected() -> None:
    with pytest.raises(cv.Invalid, match="required key not provided"):
        CONFIG_SCHEMA({"type": "led", "name": "LED"})


def test_reverse_encoder_needs_no_pin() -> None:
    config = CONFIG_SCHEMA({"type": "reverse_encoder", "name": "Encoder Reverse"})
    assert "pin" not in config


def test_led_gets_its_pin(tmp_path: Path) -> None:
    main = generate_cpp(
        tmp_path,
        HUB_YAML
        + """
switch:
  - platform: ratgdo
    id: status_led
    type: led
    name: LED
    pin: GPIO2
""",
    )
    assert "status_led->set_pin(" in main


@pytest.mark.parametrize("pin", ["", "    pin: GPIO2\n"])
def test_reverse_encoder_gets_no_pin(tmp_path: Path, pin: str) -> None:
    """RATGDOSwitch knows it by having none, so one left in the config is not passed on."""
    main = generate_cpp(
        tmp_path,
        HUB_YAML
        + "  protocol: drycontact\n"
        + ENCODER_YAML
        + """
switch:
  - platform: ratgdo
    id: reverse
    type: reverse_encoder
    name: Encoder Reverse
"""
        + pin,
    )
    assert "reverse->set_parent(" in main
    assert "reverse->set_pin(" not in main
