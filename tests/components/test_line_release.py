"""Tests for which boards release the opener's line when the chip hangs while sending."""

from pathlib import Path

from esphome.core import EsphomeError
import pytest

from components.ratgdo import FILTER_SOURCE_FILES

from .conftest import ESP8266_SECPLUS1, ESP8266_SECPLUS2, defines, generate_cpp

# Drives timer1 too
PWM_YAML = """
output:
  - platform: esp8266_pwm
    id: pwm
    pin: D5
"""


def test_security_1_on_esp8266_releases_the_line(tmp_path: Path) -> None:
    generate_cpp(tmp_path, ESP8266_SECPLUS1)
    assert "RATGDO_USE_LINE_RELEASE" in defines()
    assert "line_release_esp8266.cpp" not in FILTER_SOURCE_FILES()


def test_a_second_user_of_the_timer_is_refused(tmp_path: Path) -> None:
    with pytest.raises(EsphomeError, match="ratgdo.* hardware timer 1"):
        generate_cpp(tmp_path, ESP8266_SECPLUS1 + PWM_YAML)


def test_security_2_on_esp8266_leaves_the_timer_to_others(tmp_path: Path) -> None:
    generate_cpp(tmp_path, ESP8266_SECPLUS2 + PWM_YAML)
    assert "RATGDO_USE_LINE_RELEASE" not in defines()
    assert "line_release_esp8266.cpp" in FILTER_SOURCE_FILES()
