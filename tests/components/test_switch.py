"""Tests for the switch platform's pin: the LED needs one, Encoder Reverse has none."""

from collections.abc import Callable
from pathlib import Path

import esphome.config_validation as cv
import pytest

from components.ratgdo.switch import CONFIG_SCHEMA

from .conftest import ENCODER_YAML, HUB_YAML, LIMIT_SWITCHES, defines, generate_cpp


def test_led_without_a_pin_is_rejected() -> None:
    with pytest.raises(cv.Invalid, match="required key not provided"):
        CONFIG_SCHEMA({"type": "led", "name": "LED"})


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


CLOSE_WARNING_YAML = """
switch:
  - platform: ratgdo
    id: warning
    type: close_warning_light
    name: Close warning light
"""
CLOSING_DELAY_YAML = """
number:
  - platform: ratgdo
    type: closing_delay
    name: Closing delay
"""


def test_the_close_warning_light_gets_the_closing_delay(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + CLOSE_WARNING_YAML + CLOSING_DELAY_YAML)
    assert "::warning->on_door_action_delayed(" in main
    assert defines()["RATGDO_DOOR_ACTION_DELAYED_OBSERVED"] == "1"


def test_the_close_warning_light_needs_a_closing_delay(
    refused: Callable[[str], str],
) -> None:
    output = refused(HUB_YAML + CLOSE_WARNING_YAML)
    assert "requires a ratgdo number of type closing_delay" in output


def test_the_close_warning_light_needs_a_light(refused: Callable[[str], str]) -> None:
    output = refused(
        HUB_YAML + LIMIT_SWITCHES + CLOSE_WARNING_YAML + CLOSING_DELAY_YAML
    )
    assert "requires protocol secplusv1 or secplusv2" in output
