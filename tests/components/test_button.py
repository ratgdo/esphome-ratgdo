"""Tests for the ratgdo button platform."""

from collections.abc import Callable
from typing import Any

import esphome.config_validation as cv
import pytest

from components.ratgdo.button import final_validate


@pytest.mark.parametrize("encoder_key", ["encoder_sensor", "encoder_pin_a"])
def test_encoder_reset_accepted_with_an_encoder(
    encoder_key: str, set_component_config: Callable[[str, Any], None]
) -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    set_component_config("ratgdo", {"id": "hub", encoder_key: "x"})
    assert final_validate(button) is button


def test_encoder_reset_rejected_without_an_encoder(
    set_component_config: Callable[[str, Any], None],
) -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    set_component_config("ratgdo", {"id": "hub"})
    with pytest.raises(cv.Invalid, match="requires an encoder"):
        final_validate(button)


def test_other_types_need_no_encoder(
    set_component_config: Callable[[str, Any], None],
) -> None:
    button = {"type": "sync", "ratgdo_id": "hub"}
    set_component_config("ratgdo", {"id": "hub"})
    assert final_validate(button) is button
