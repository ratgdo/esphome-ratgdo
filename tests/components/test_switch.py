"""Tests for the switch platform: the LED's pin, and the encoder that Encoder Reverse needs."""

from collections.abc import Callable

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.switch import CONFIG_SCHEMA, final_validate


def test_led_without_a_pin_is_rejected() -> None:
    with pytest.raises(cv.Invalid, match="required key not provided"):
        CONFIG_SCHEMA({"type": "led", "name": "LED"})


def test_reverse_encoder_needs_no_pin() -> None:
    config = CONFIG_SCHEMA({"type": "reverse_encoder", "name": "Encoder Reverse"})
    assert "pin" not in config


def test_reverse_encoder_accepted_with_an_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "encoder_sensor": "x"})
    final_validate({"type": "reverse_encoder", "ratgdo_id": "hub"})


def test_reverse_encoder_rejected_without_an_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub"})
    with pytest.raises(cv.Invalid, match="reverse_encoder switch requires an encoder"):
        final_validate({"type": "reverse_encoder", "ratgdo_id": "hub"})


def test_the_led_needs_no_encoder(set_hub: Callable[[ConfigType], None]) -> None:
    set_hub({"id": "hub"})
    final_validate({"type": "led", "ratgdo_id": "hub"})
