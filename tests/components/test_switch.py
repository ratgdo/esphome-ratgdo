"""Tests for the LED's pin and the Encoder Reverse switch in generated code."""

from pathlib import Path

import esphome.config_validation as cv
import pytest

from components.ratgdo.switch import CONFIG_SCHEMA

from .conftest import ENCODER_YAML, HUB_YAML, assert_hub_runs, generate_cpp


def test_led_without_a_pin_is_rejected() -> None:
    with pytest.raises(cv.Invalid, match="required key not provided"):
        CONFIG_SCHEMA({"type": "led", "name": "LED"})


def test_the_hub_sets_up_and_dumps_the_led(tmp_path: Path) -> None:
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
    assert_hub_runs(main, "status_led", "log_switch", "LED")


@pytest.mark.parametrize("pin", ["", "    pin: GPIO2\n"])
def test_the_hub_loads_and_dumps_reverse_encoder(tmp_path: Path, pin: str) -> None:
    """A pin left in the config is not used."""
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
    assert_hub_runs(main, "reverse", "log_switch", "Reverse Encoder")
