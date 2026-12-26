"""Tests for the ESPHome version Security+ needs on ESP8266."""

from collections.abc import Callable

from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import PlatformFramework
from esphome.core import CORE
import pytest

from components.ratgdo import validate_uart

ESP32 = PlatformFramework.ESP32_IDF
ESP8266 = PlatformFramework.ESP8266_ARDUINO

Validate = Callable[[PlatformFramework, str, str], dict]


@pytest.fixture
def validate(
    set_core_config: Callable[..., None], monkeypatch: pytest.MonkeyPatch
) -> Validate:
    """Run validate_uart() on a config with a uart: block under the given ESPHome version."""

    def run(platform: PlatformFramework, protocol: str, version: str) -> dict:
        set_core_config(platform)
        CORE.loaded_integrations.add(uart.DOMAIN)
        monkeypatch.setattr(cv, "ESPHOME_VERSION", version)
        return validate_uart(
            {"protocol": protocol, "output_gdo_pin": {}, "input_gdo_pin": {}}
        )

    return run


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
def test_esp8266_security_plus_needs_2026_12_3(
    validate: Validate, protocol: str
) -> None:
    with pytest.raises(cv.Invalid, match="2026.12.3"):
        validate(ESP8266, protocol, "2026.12.2")
    assert "uart_id" in validate(ESP8266, protocol, "2026.12.3")


@pytest.mark.parametrize(
    ("platform", "protocol"), [(ESP32, "secplusv2"), (ESP8266, "drycontact")]
)
def test_other_builds_keep_the_older_minimum(
    validate: Validate, platform: PlatformFramework, protocol: str
) -> None:
    assert "uart_id" not in validate(platform, protocol, "2026.12.2")
