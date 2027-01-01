"""Tests for the hub's encoder and limit switch settings: which of them go together."""

from collections.abc import Callable
from pathlib import Path

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo import validate_protocol

from .conftest import (
    ENCODER_YAML,
    HUB_YAML,
    LIMIT_SWITCHES,
    assert_hub_calls,
    defines,
    generate_cpp,
)

NOT_BOTH = "cannot use limit switch sensors and encoder_sensor"
ONE_OF_THEM = "requires either both"
DRY_CONTACT_ONLY = "only valid when using protocol drycontact"
BOTH_PINS = "requires both encoder_pin_a and encoder_pin_b"
NO_ENCODER = "only valid when using encoder_sensor"
ENCODER = {"encoder_sensor": "x", "encoder_pin_a": 1, "encoder_pin_b": 2}
OPEN_SWITCH = {"dry_contact_open_sensor": "x"}
CLOSE_SWITCH = {"dry_contact_close_sensor": "x"}
ENCODER_ENTITY = """
sensor:
  - platform: ratgdo
    ratgdo_id: hub
    type: encoder
    name: Encoder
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
            NOT_BOTH,
            id="dry-encoder-and-open-switch",
        ),
        pytest.param(
            "drycontact",
            ENCODER | CLOSE_SWITCH,
            NOT_BOTH,
            id="dry-encoder-and-close-switch",
        ),
        pytest.param(
            "drycontact",
            ENCODER | OPEN_SWITCH | CLOSE_SWITCH,
            NOT_BOTH,
            id="dry-encoder-and-switches",
        ),
        pytest.param("drycontact", {}, ONE_OF_THEM, id="dry-nothing"),
        pytest.param("drycontact", OPEN_SWITCH, ONE_OF_THEM, id="dry-open-switch"),
        pytest.param("drycontact", CLOSE_SWITCH, ONE_OF_THEM, id="dry-close-switch"),
        pytest.param("secplusv1", OPEN_SWITCH, DRY_CONTACT_ONLY, id="v1-open-switch"),
        pytest.param("secplusv2", CLOSE_SWITCH, DRY_CONTACT_ONLY, id="v2-close-switch"),
        pytest.param(
            "secplusv2",
            {"encoder_sensor": "x", "encoder_pin_a": 1},
            BOTH_PINS,
            id="encoder-without-pin-b",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_sensor": "x", "encoder_pin_b": 2},
            BOTH_PINS,
            id="encoder-without-pin-a",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_pin_a": 1},
            NO_ENCODER,
            id="pin-a-without-encoder",
        ),
        pytest.param(
            "secplusv2",
            {"encoder_pin_b": 2},
            NO_ENCODER,
            id="pin-b-without-encoder",
        ),
    ],
)
def test_settings_that_do_not_go_together(
    protocol: str, settings: ConfigType, message: str
) -> None:
    with pytest.raises(cv.Invalid, match=message):
        validate_protocol(hub(protocol, settings))


def test_another_sensor_as_the_encoder_is_refused(
    refused: Callable[[str], str],
) -> None:
    other = ENCODER_YAML.replace("ratgdo\n    type: encoder", "template")
    output = refused(HUB_YAML + other)
    assert "doesn't inherit from ratgdo::RATGDOEncoderSensor" in output


def test_limit_switches_with_an_encoder_sensor_are_refused(
    refused: Callable[[str], str],
) -> None:
    output = refused(HUB_YAML + LIMIT_SWITCHES + ENCODER_ENTITY)
    assert "encoder sensor requires an encoder" in output


def test_the_hub_compiles_in_the_encoder(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML + ENCODER_YAML)
    assert "RATGDO_USE_ENCODER" in defines()


def test_without_an_encoder_its_code_is_left_out(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert "RATGDO_USE_ENCODER" not in defines()


def test_the_hub_loads_the_calibration_and_dumps_the_encoder(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + "  protocol: drycontact\n" + ENCODER_YAML)
    call = "::hub->setup_encoder_sensor(::encoder);"
    assert_hub_calls(main, call, "encoder", "log_sensor", "Encoder")
