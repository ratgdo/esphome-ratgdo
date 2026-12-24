"""Tests for the obstruction pin compatibility with older configs."""

from collections.abc import Callable, Generator
import logging
from pathlib import Path

from esphome.components import esp32, esp8266
from esphome.config import path_context
from esphome.const import PlatformFramework
import pytest

from components.ratgdo import translate_obst_sleep_low, validate_input_obst_pin

from .conftest import HUB_YAML, generate_cpp

ESP32_DATA = {esp32.KEY_VARIANT: "ESP32", esp32.KEY_BOARD: "wemos_d1_mini32"}
ESP8266_DATA = {esp8266.KEY_BOARD: "d1_mini"}
GPIO4_FALLBACK = "GPIO4 on a v3.2 board"
DEPRECATED = "obst_sleep_low is deprecated"
IGNORED = "obst_sleep_low is ignored"


@pytest.fixture
def esp32_core(set_core_config: Callable[..., None]) -> None:
    """Validate pins as on a classic ESP32 board."""
    set_core_config(PlatformFramework.ESP32_IDF, platform_data=ESP32_DATA)


@pytest.fixture
def esp8266_core(set_core_config: Callable[..., None]) -> None:
    """Validate pins as on an ESP8266 D1 mini."""
    set_core_config(PlatformFramework.ESP8266_ARDUINO, platform_data=ESP8266_DATA)


@pytest.fixture
def pin_path() -> Generator[None]:
    """Report pin errors under ratgdo.input_obst_pin, as a real config would."""
    token = path_context.set(["ratgdo", "input_obst_pin"])
    yield
    path_context.reset(token)


@pytest.mark.usefixtures("esp32_core", "pin_path")
@pytest.mark.parametrize("pin", ["GPIO4", 4, {"number": "GPIO4"}])
def test_bare_gpio4_is_pulled_up_and_inverted(pin: str | int | dict[str, str]) -> None:
    value = validate_input_obst_pin(pin)
    assert value["inverted"] is True
    assert value["mode"]["pullup"] is True


@pytest.mark.usefixtures("esp32_core", "pin_path")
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


@pytest.mark.usefixtures("esp8266_core", "pin_path")
def test_gpio4_on_esp8266_is_untouched() -> None:
    value = validate_input_obst_pin("GPIO4")
    assert value["inverted"] is False
    assert value["mode"]["pullup"] is False


@pytest.mark.usefixtures("esp32_core")
@pytest.mark.parametrize(
    "pin",
    [
        {"number": "GPIO4", "inverted": False},
        {"number": "GPIO4", "mode": "INPUT_PULLUP"},
    ],
)
def test_obst_sleep_low_is_ignored_with_a_new_format_pin(
    pin: dict[str, str | bool], caplog: pytest.LogCaptureFixture
) -> None:
    with caplog.at_level(logging.WARNING):
        config = translate_obst_sleep_low(
            {"input_obst_pin": pin, "obst_sleep_low": True}
        )
    assert config == {"input_obst_pin": pin}
    assert IGNORED in caplog.text


@pytest.mark.usefixtures("esp32_core", "pin_path")
@pytest.mark.parametrize(
    ("pin", "sleep_low", "inverted", "pullup"),
    [
        ("D7", True, False, False),
        ("D7", False, True, True),
        ({"number": "GPIO23"}, True, False, False),
    ],
)
def test_obst_sleep_low_on_esp32_sets_inverted_and_pullup(
    pin: str | dict[str, str],
    sleep_low: bool,
    inverted: bool,
    pullup: bool,
    caplog: pytest.LogCaptureFixture,
) -> None:
    with caplog.at_level(logging.WARNING):
        config = translate_obst_sleep_low(
            {"input_obst_pin": pin, "obst_sleep_low": sleep_low}
        )
    value = validate_input_obst_pin(config["input_obst_pin"])
    assert "obst_sleep_low" not in config
    assert value["inverted"] is inverted
    assert value["mode"]["pullup"] is pullup
    assert DEPRECATED in caplog.text


@pytest.mark.usefixtures("esp32_core", "pin_path")
def test_obst_sleep_low_applies_to_the_default_pin() -> None:
    config = translate_obst_sleep_low({"obst_sleep_low": True})
    value = validate_input_obst_pin(config["input_obst_pin"])
    assert value["number"] == 23  # D7 on a D1 mini ESP32
    assert value["inverted"] is False
    assert value["mode"]["pullup"] is False


@pytest.mark.usefixtures("esp8266_core", "pin_path")
@pytest.mark.parametrize(("sleep_low", "inverted"), [(True, False), (False, True)])
def test_obst_sleep_low_on_esp8266_sets_inverted_only(
    sleep_low: bool, inverted: bool, caplog: pytest.LogCaptureFixture
) -> None:
    with caplog.at_level(logging.WARNING):
        config = translate_obst_sleep_low(
            {"input_obst_pin": "D7", "obst_sleep_low": sleep_low}
        )
    value = validate_input_obst_pin(config["input_obst_pin"])
    assert value["inverted"] is inverted
    assert value["mode"]["pullup"] is False
    assert DEPRECATED in caplog.text


@pytest.mark.usefixtures("esp32_core", "pin_path")
def test_obst_sleep_low_wins_over_the_gpio4_fallback(
    caplog: pytest.LogCaptureFixture,
) -> None:
    with caplog.at_level(logging.WARNING):
        config = translate_obst_sleep_low(
            {"input_obst_pin": "GPIO4", "obst_sleep_low": True}
        )
        value = validate_input_obst_pin(config["input_obst_pin"])
    assert value["inverted"] is False
    assert value["mode"]["pullup"] is False
    assert DEPRECATED in caplog.text
    assert GPIO4_FALLBACK not in caplog.text


@pytest.mark.usefixtures("esp32_core")
def test_config_without_obst_sleep_low_is_unchanged(
    caplog: pytest.LogCaptureFixture,
) -> None:
    raw = {"input_obst_pin": "GPIO4"}
    with caplog.at_level(logging.WARNING):
        config = translate_obst_sleep_low(raw)
    assert config is raw
    assert caplog.text == ""


@pytest.mark.usefixtures("esp32_core")
def test_obst_sleep_low_without_an_obstruction_pin_is_dropped() -> None:
    config = translate_obst_sleep_low({"input_obst_pin": None, "obst_sleep_low": True})
    assert config == {"input_obst_pin": None}


PIN_YAML = """  input_obst_pin:
    number: GPIO4
    inverted: true
    mode: INPUT_PULLUP
"""


def test_the_pin_is_set_on_the_hub(tmp_path: Path) -> None:
    assert PIN_YAML in HUB_YAML
    assert "hub->set_input_obst_pin(" in generate_cpp(tmp_path, HUB_YAML)


def test_a_board_without_an_obstruction_pin_is_accepted(tmp_path: Path) -> None:
    """The hub never gets a pin, so its C++ code has to do without one."""
    yaml = HUB_YAML.replace(PIN_YAML, "  input_obst_pin: none\n")
    assert "set_input_obst_pin" not in generate_cpp(tmp_path, yaml)
