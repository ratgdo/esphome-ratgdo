"""Tests for the LED and the Encoder Reverse switch, which have a class of their own."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, generate_cpp

LED_YAML = """
switch:
  - platform: ratgdo
    id: led
    type: led
    pin: GPIO2
    name: LED
"""

REVERSE_YAML = """
switch:
  - platform: ratgdo
    id: reverse
    type: reverse_encoder
    name: Encoder Reverse
"""


@pytest.mark.parametrize(
    ("yaml", "code"),
    [
        pytest.param(LED_YAML, "ratgdo::RATGDOSwitch", id="led"),
        pytest.param(LED_YAML, "led->set_pin(", id="led_pin"),
        pytest.param(
            REVERSE_YAML,
            "ratgdo::RATGDOReverseEncoderSwitch",
            id="reverse_encoder",
        ),
    ],
)
def test_switch_generates(tmp_path: Path, yaml: str, code: str) -> None:
    assert code in generate_cpp(tmp_path, HUB_YAML + yaml)


def test_reverse_encoder_has_no_pin(tmp_path: Path) -> None:
    assert "reverse->set_pin(" not in generate_cpp(tmp_path, HUB_YAML + REVERSE_YAML)
