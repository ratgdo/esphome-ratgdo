"""Tests for the validation of the entities that need a door encoder."""

from collections.abc import Callable
from typing import Any

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.binary_sensor import (
    FINAL_VALIDATE_SCHEMA as binary_sensor_validate,
)
from components.ratgdo.button import FINAL_VALIDATE_SCHEMA as button_validate
from components.ratgdo.sensor import FINAL_VALIDATE_SCHEMA as sensor_validate
from components.ratgdo.switch import FINAL_VALIDATE_SCHEMA as switch_validate

Validate = Callable[[ConfigType], Any]
SetHub = Callable[[ConfigType], None]

NEED_AN_ENCODER = [
    (binary_sensor_validate, "manually_operated", "binary sensor"),
    (button_validate, "reset_encoder_calibration", "button"),
    (sensor_validate, "encoder", "sensor"),
    (switch_validate, "reverse_encoder", "switch"),
]


@pytest.mark.parametrize(("validate", "entity_type", "platform"), NEED_AN_ENCODER)
def test_accepted_with_an_encoder(
    set_hub: SetHub, validate: Validate, entity_type: str, platform: str
) -> None:
    set_hub({"id": "hub", "encoder_sensor": "x"})
    validate({"type": entity_type, "ratgdo_id": "hub"})


@pytest.mark.parametrize(("validate", "entity_type", "platform"), NEED_AN_ENCODER)
def test_refused_without_an_encoder(
    set_hub: SetHub, validate: Validate, entity_type: str, platform: str
) -> None:
    set_hub({"id": "hub"})
    with pytest.raises(cv.Invalid, match=f"{entity_type} {platform} requires"):
        validate({"type": entity_type, "ratgdo_id": "hub"})


@pytest.mark.parametrize(
    ("validate", "entity_type"),
    [
        (binary_sensor_validate, "obstruction"),
        (button_validate, "sync"),
        (sensor_validate, "distance"),
        (switch_validate, "led"),
    ],
)
def test_the_others_need_no_encoder(
    set_hub: SetHub, validate: Validate, entity_type: str
) -> None:
    set_hub({"id": "hub"})
    validate({"type": entity_type, "ratgdo_id": "hub"})
