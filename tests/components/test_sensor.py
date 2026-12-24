"""Tests for the encoder sensor's validation: it needs a hub that uses the encoder."""

from collections.abc import Callable
from pathlib import Path

from esphome.config import read_config
import esphome.config_validation as cv
from esphome.core import CORE
from esphome.types import ConfigType
import pytest

from components.ratgdo.sensor import final_validate

from .conftest import HUB_YAML

LIMIT_SWITCHES = """
  protocol: drycontact
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
binary_sensor:
  - platform: template
    id: open_limit
  - platform: template
    id: close_limit
"""
ENCODER_ENTITY = """
sensor:
  - platform: ratgdo
    ratgdo_id: hub
    type: encoder
    name: Encoder
"""


def test_encoder_accepted_with_an_encoder_on_the_hub(
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "encoder_sensor": "x"})
    final_validate({"type": "encoder", "ratgdo_id": "hub"})


def test_encoder_rejected_without_an_encoder_on_the_hub(
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub"})
    with pytest.raises(cv.Invalid, match="encoder sensor requires an encoder"):
        final_validate({"type": "encoder", "ratgdo_id": "hub"})


def test_other_sensors_need_no_encoder(
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub"})
    final_validate({"type": "openings", "ratgdo_id": "hub"})


@pytest.mark.parametrize(
    ("entities", "valid"),
    [
        pytest.param("", True, id="limit_switches"),
        pytest.param(ENCODER_ENTITY, False, id="with_encoder_sensor"),
    ],
)
def test_limit_switches_take_no_encoder_sensor(
    tmp_path: Path, entities: str, valid: bool
) -> None:
    path = tmp_path / "test.yaml"
    path.write_text(HUB_YAML + LIMIT_SWITCHES.lstrip("\n") + entities)
    CORE.config_path = path
    assert (read_config({}) is not None) is valid
