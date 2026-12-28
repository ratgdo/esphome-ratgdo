"""Tests for which boards release the opener's line when the chip hangs while sending."""

from pathlib import Path

from esphome.core import EsphomeError
import pytest

from components.ratgdo import FILTER_SOURCE_FILES

from .conftest import (
    ESP8266_SECPLUS1,
    ESP8266_SECPLUS2,
    ESP8266_YAML,
    LIMIT_SWITCHES,
    defines,
    generate_cpp,
)

# Drives timer1 too
PWM_YAML = """
output:
  - platform: esp8266_pwm
    id: pwm
    pin: D5
"""

DISCRETE_PINS = "  discrete_open_pin: D0\n  discrete_close_pin: D8\n"
INVERTED_CLOSE_PIN = """\
  discrete_close_pin:
    number: D8
    inverted: true
"""


def test_a_second_user_of_the_timer_is_refused(tmp_path: Path) -> None:
    with pytest.raises(EsphomeError, match="ratgdo.* hardware timer 1"):
        generate_cpp(tmp_path, ESP8266_SECPLUS1 + PWM_YAML)


def test_security_2_on_esp8266_leaves_the_timer_to_others(tmp_path: Path) -> None:
    generate_cpp(tmp_path, ESP8266_SECPLUS2 + PWM_YAML)
    assert "RATGDO_USE_LINE_RELEASE" not in defines()
    assert "line_release_esp8266.cpp" in FILTER_SOURCE_FILES()


@pytest.mark.parametrize(
    ("config", "low", "high"),
    [
        # Low releases the line on Security+ 1.0, though its pin is inverted
        pytest.param(ESP8266_SECPLUS1, str(1 << 5), "0", id="secplusv1"),
        pytest.param(
            ESP8266_YAML + LIMIT_SWITCHES, str(1 << 5), "0", id="single-button"
        ),
        # As on the v2.5i boards; the open pin, GPIO16, is left out
        pytest.param(
            ESP8266_YAML + DISCRETE_PINS + LIMIT_SWITCHES,
            str(1 << 5 | 1 << 15),
            "0",
            id="discrete",
        ),
        pytest.param(
            ESP8266_YAML + INVERTED_CLOSE_PIN + LIMIT_SWITCHES,
            str(1 << 5),
            str(1 << 15),
            id="inverted",
        ),
    ],
)
def test_a_hang_leaves_each_output_released(
    tmp_path: Path, config: str, low: str, high: str
) -> None:
    generate_cpp(tmp_path, config)
    assert "line_release_esp8266.cpp" not in FILTER_SOURCE_FILES()
    values = defines()
    assert "RATGDO_USE_LINE_RELEASE" in values
    assert values["RATGDO_LINE_RELEASE_LOW"] == low
    assert values["RATGDO_LINE_RELEASE_HIGH"] == high
