"""Tests for the secplus library and the ESP32's RMT driver: only Security+ 2.0 builds them."""

from pathlib import Path

from esphome.components.esp32 import KEY_COMPONENTS, get_excluded_builtin_components
from esphome.components.esp32.const import KEY_ESP32
from esphome.core import CORE
import pytest

from .conftest import (
    ESP8266_SECPLUS1,
    ESP8266_SECPLUS2,
    ESP8266_YAML,
    HUB_YAML,
    LIMIT_SWITCHES,
    generate_cpp,
)

RMT = "esp_driver_rmt"


def test_secplusv2_on_esp32_builds_both(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML + "  protocol: secplusv2\n")
    assert "secplus" in CORE.data[KEY_ESP32][KEY_COMPONENTS]
    assert RMT not in get_excluded_builtin_components()


@pytest.mark.parametrize(
    "protocol",
    [
        pytest.param("  protocol: secplusv1\n", id="secplusv1"),
        pytest.param(LIMIT_SWITCHES, id="drycontact"),
    ],
)
def test_other_protocols_on_esp32_build_neither(tmp_path: Path, protocol: str) -> None:
    generate_cpp(tmp_path, HUB_YAML + protocol)
    assert "secplus" not in CORE.data[KEY_ESP32][KEY_COMPONENTS]
    assert RMT in get_excluded_builtin_components()


def test_secplusv2_on_esp8266_builds_the_library(tmp_path: Path) -> None:
    generate_cpp(tmp_path, ESP8266_SECPLUS2)
    assert "secplus" in CORE.platformio_libraries


@pytest.mark.parametrize(
    "yaml",
    [
        pytest.param(ESP8266_SECPLUS1, id="secplusv1"),
        pytest.param(ESP8266_YAML + LIMIT_SWITCHES, id="drycontact"),
    ],
)
def test_other_protocols_on_esp8266_do_not(tmp_path: Path, yaml: str) -> None:
    generate_cpp(tmp_path, yaml)
    assert "secplus" not in CORE.platformio_libraries
