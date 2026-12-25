"""Tests for the encoder sensor's validation: it needs a hub that uses the encoder."""

from collections.abc import Callable
from pathlib import Path

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.sensor import final_validate

from .conftest import HUB_YAML, generate_cpp

LIMIT_SWITCHES = """\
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
    set_hub({"id": "hub", "protocol": "secplusv2"})
    final_validate({"type": "openings", "ratgdo_id": "hub"})


def test_limit_switches_without_an_encoder_sensor(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML + LIMIT_SWITCHES)


def test_limit_switches_with_an_encoder_sensor_are_refused(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with pytest.raises(AssertionError, match="failed validation"):
        generate_cpp(tmp_path, HUB_YAML + LIMIT_SWITCHES + ENCODER_ENTITY)
    assert "encoder sensor requires an encoder" in capsys.readouterr().out
