"""Tests for the ESPHome version Security+ needs on ESP8266."""

from collections.abc import Callable

from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import PlatformFramework
from esphome.core import CORE
import pytest

from components.ratgdo import validate_uart


def config(protocol: str) -> dict:
    return {"protocol": protocol, "output_gdo_pin": {}, "input_gdo_pin": {}}


@pytest.fixture(autouse=True)
def uart_block(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(CORE, "loaded_integrations", {uart.DOMAIN})


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
def test_esp8266_security_plus_refuses_older_esphome(
    set_core_config: Callable[..., None],
    monkeypatch: pytest.MonkeyPatch,
    protocol: str,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO)
    monkeypatch.setattr(cv, "ESPHOME_VERSION", "2026.12.2")
    with pytest.raises(cv.Invalid, match="2026.12.3"):
        validate_uart(config(protocol))


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
def test_esp8266_security_plus_accepts_2026_12_3(
    set_core_config: Callable[..., None],
    monkeypatch: pytest.MonkeyPatch,
    protocol: str,
) -> None:
    set_core_config(PlatformFramework.ESP8266_ARDUINO)
    monkeypatch.setattr(cv, "ESPHOME_VERSION", "2026.12.3")
    assert "uart_id" in validate_uart(config(protocol))


@pytest.mark.parametrize(
    ("platform", "protocol"),
    [
        pytest.param(PlatformFramework.ESP32_IDF, "secplusv2", id="esp32"),
        pytest.param(PlatformFramework.ESP8266_ARDUINO, "drycontact", id="dry-contact"),
    ],
)
def test_other_builds_keep_the_older_minimum(
    set_core_config: Callable[..., None],
    monkeypatch: pytest.MonkeyPatch,
    platform: PlatformFramework,
    protocol: str,
) -> None:
    set_core_config(platform)
    monkeypatch.setattr(cv, "ESPHOME_VERSION", "2026.12.2")
    assert "uart_id" not in validate_uart(config(protocol))
