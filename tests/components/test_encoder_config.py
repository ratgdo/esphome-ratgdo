"""Tests for the hub's encoder and limit switch settings: which of them go together."""

from pathlib import Path

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo import validate_protocol

from .conftest import HUB_YAML, generate_cpp

ENCODER = {"encoder_sensor": "x", "encoder_pin_a": 1, "encoder_pin_b": 2}
OPEN_SWITCH = {"dry_contact_open_sensor": "x"}
CLOSE_SWITCH = {"dry_contact_close_sensor": "x"}
ENCODER_YAML = """\
  encoder_sensor: count
  encoder_pin_a: GPIO22
  encoder_pin_b: GPIO23
sensor:
"""


def hub(protocol: str, settings: ConfigType) -> ConfigType:
    return {"protocol": protocol, "emulate_wall_panel": "auto", **settings}


@pytest.mark.parametrize(
    ("protocol", "settings"),
    [
        pytest.param("drycontact", ENCODER, id="dry-encoder"),
        pytest.param("drycontact", OPEN_SWITCH | CLOSE_SWITCH, id="dry-switches"),
        pytest.param("secplusv1", ENCODER, id="v1-encoder"),
        pytest.param("secplusv2", ENCODER, id="v2-encoder"),
        pytest.param("secplusv2", {}, id="v2"),
    ],
)
def test_settings_that_go_together(protocol: str, settings: ConfigType) -> None:
    config = hub(protocol, settings)
    assert validate_protocol(config) is config


@pytest.mark.parametrize(
    ("protocol", "settings", "message"),
    [
        pytest.param(
            "drycontact",
            ENCODER | OPEN_SWITCH,
            "cannot use limit switch sensors and encoder_sensor",
            id="dry-encoder-and-open-switch",
        ),
        pytest.param(
            "drycontact",
            ENCODER | CLOSE_SWITCH,
            "cannot use limit switch sensors and encoder_sensor",
            id="dry-encoder-and-close-switch",
        ),
        pytest.param(
            "drycontact",
            ENCODER | OPEN_SWITCH | CLOSE_SWITCH,
            "cannot use limit switch sensors and encoder_sensor",
            id="dry-encoder-and-switches",
        ),
        pytest.param("drycontact", {}, "requires either both", id="dry-nothing"),
        pytest.param(
            "drycontact", OPEN_SWITCH, "requires either both", id="dry-open-switch"
        ),
        pytest.param(
            "drycontact", CLOSE_SWITCH, "requires either both", id="dry-close-switch"
        ),
        pytest.param(
            "secplusv1", OPEN_SWITCH, "only valid when using", id="v1-open-switch"
        ),
        pytest.param(
            "secplusv2", CLOSE_SWITCH, "only valid when using", id="v2-close-switch"
        ),
        pytest.param(
            "secplusv2",
            {"encoder_sensor": "x", "encoder_pin_a": 1},
            "requires both encoder_pin_a and encoder_pin_b",
            id="encoder-without-pin-b",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_sensor": "x", "encoder_pin_b": 2},
            "requires both encoder_pin_a and encoder_pin_b",
            id="encoder-without-pin-a",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_pin_a": 1},
            "only valid when using encoder_sensor",
            id="pin-a-without-encoder",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_pin_b": 2},
            "only valid when using encoder_sensor",
            id="pin-b-without-encoder",
        ),
    ],
)
def test_settings_that_do_not_go_together(
    protocol: str, settings: ConfigType, message: str
) -> None:
    with pytest.raises(cv.Invalid, match=message):
        validate_protocol(hub(protocol, settings))


def test_the_encoder_sensor_is_a_ratgdo_encoder(tmp_path: Path) -> None:
    sensor = "  - {platform: ratgdo, type: encoder, id: count, name: Encoder}\n"
    assert "set_encoder_sensor(count)" in generate_cpp(
        tmp_path, HUB_YAML + ENCODER_YAML + sensor
    )


def test_another_sensor_as_the_encoder_is_refused(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    sensor = "  - {platform: template, id: count, name: Count}\n"
    with pytest.raises(AssertionError, match="failed validation"):
        generate_cpp(tmp_path, HUB_YAML + ENCODER_YAML + sensor)
    assert "RATGDOEncoderSensor" in capsys.readouterr().out
