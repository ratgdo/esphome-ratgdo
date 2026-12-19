"""Tests for the obstruction pin compatibility with older v3.2 configs."""

from collections.abc import Generator
from pathlib import Path
import sys

import pytest

# Add repo root to path so components.ratgdo is importable
sys.path.insert(0, str(Path(__file__).parent.parent.parent))

from esphome.components import (
    esp32,  # noqa: E402
    esp8266,  # noqa: E402
)
from esphome.config import path_context  # noqa: E402
from esphome.const import KEY_CORE, KEY_TARGET_FRAMEWORK, KEY_TARGET_PLATFORM  # noqa: E402
from esphome.core import CORE  # noqa: E402

from components.ratgdo import validate_input_obst_pin  # noqa: E402


@pytest.fixture(autouse=True)
def esp32_core() -> Generator[None, None, None]:
    """Validate pins as on a classic ESP32 board."""
    CORE.reset()
    CORE.data[KEY_CORE] = {
        KEY_TARGET_PLATFORM: "esp32",
        KEY_TARGET_FRAMEWORK: "esp-idf",
    }
    CORE.data[esp32.KEY_ESP32] = {
        esp32.KEY_VARIANT: "ESP32",
        esp32.KEY_BOARD: "esp32dev",
    }
    token = path_context.set(["ratgdo", "input_obst_pin"])
    yield
    path_context.reset(token)
    CORE.reset()


@pytest.mark.parametrize("pin", ["GPIO4", 4, {"number": "GPIO4"}])
def test_bare_gpio4_is_pulled_up_and_inverted(pin: str | int | dict[str, str]) -> None:
    value = validate_input_obst_pin(pin)
    assert value["inverted"] is True
    assert value["mode"]["pullup"] is True


@pytest.mark.parametrize(
    ("pin", "inverted", "pullup"),
    [
        ({"number": "GPIO4", "inverted": False}, False, False),
        ({"number": "GPIO4", "mode": "INPUT"}, False, False),
        ({"number": "GPIO4", "mode": "INPUT_PULLUP", "inverted": True}, True, True),
        ("GPIO23", False, False),
    ],
)
def test_explicit_or_other_pins_are_untouched(
    pin: str | dict[str, str | bool], inverted: bool, pullup: bool
) -> None:
    value = validate_input_obst_pin(pin)
    assert value["inverted"] is inverted
    assert value["mode"]["pullup"] is pullup


def test_gpio4_on_esp8266_is_untouched() -> None:
    CORE.data[KEY_CORE] = {
        KEY_TARGET_PLATFORM: "esp8266",
        KEY_TARGET_FRAMEWORK: "arduino",
    }
    CORE.data[esp8266.KEY_ESP8266] = {esp8266.KEY_BOARD: "d1_mini"}
    value = validate_input_obst_pin("GPIO4")
    assert value["inverted"] is False
    assert value["mode"]["pullup"] is False
