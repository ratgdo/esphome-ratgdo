"""Tests for the switch platform's pin: the LED needs one, Encoder Reverse has none."""

import esphome.config_validation as cv
import pytest

from components.ratgdo.switch import CONFIG_SCHEMA


def test_led_without_a_pin_is_rejected() -> None:
    with pytest.raises(cv.Invalid, match="required key not provided"):
        CONFIG_SCHEMA({"type": "led", "name": "LED"})


def test_reverse_encoder_needs_no_pin() -> None:
    config = CONFIG_SCHEMA({"type": "reverse_encoder", "name": "Encoder Reverse"})
    assert "pin" not in config
