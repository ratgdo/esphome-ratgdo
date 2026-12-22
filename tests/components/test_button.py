"""Tests for the ratgdo button platform."""

from collections.abc import Callable

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.button import final_validate


def test_encoder_reset_accepted_with_an_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    set_hub({"id": "hub", "encoder_sensor": "x"})
    assert final_validate(button) is button


def test_encoder_reset_rejected_without_an_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    set_hub({"id": "hub"})
    with pytest.raises(cv.Invalid, match="requires an encoder"):
        final_validate(button)


def test_other_types_need_no_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    button = {"type": "sync", "ratgdo_id": "hub"}
    set_hub({"id": "hub"})
    assert final_validate(button) is button
