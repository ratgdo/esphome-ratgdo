"""Tests for which hub values get room for a subscriber."""

from collections.abc import Callable
from pathlib import Path

import pytest

from .conftest import (
    DISTANCE_YAML,
    ENCODER_YAML,
    HUB_YAML,
    defines,
    generate_cpp,
    observed,
)

SYNC_FAILED = """  on_sync_failed:
    - logger.log: "sync failed"
"""
TWO_SYNC_FAILED = """  on_sync_failed:
    - then:
        - logger.log: "first"
    - then:
        - logger.log: "second"
"""
ENTITY = """
{platform}:
  - platform: ratgdo
    type: {type}
    name: Entity
"""


def test_nothing_is_observed_without_entities(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert not observed()
    assert "RATGDO_USE_ON_SYNC_FAILED" not in defines()


@pytest.mark.parametrize(
    ("more", "function"),
    [
        pytest.param("", "esphome__lambdaaction_id__fn", id="inline"),
        pytest.param(
            "    - delay: 1s\n", "esphome__automation_id__fn", id="with_objects"
        ),
    ],
)
def test_the_hub_gets_on_sync_failed_as_a_plain_function(
    tmp_path: Path, more: str, function: str
) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + SYNC_FAILED + more)
    assert "RATGDO_USE_ON_SYNC_FAILED" in defines()
    assert f"static void {function}() {{" in main
    assert f"hub->set_on_sync_failed({function});" in main


def test_a_second_on_sync_failed_is_rejected(refused: Callable[[str], str]) -> None:
    output = refused(HUB_YAML + TWO_SYNC_FAILED)
    assert "allows only a single automation" in output


@pytest.mark.parametrize(
    "sensor_type", ["vehicle_detected", "vehicle_arriving", "vehicle_leaving"]
)
def test_only_the_configured_vehicle_sensor_is_observed(
    tmp_path: Path, sensor_type: str
) -> None:
    generate_cpp(
        tmp_path,
        HUB_YAML
        + DISTANCE_YAML
        + ENTITY.format(platform="binary_sensor", type=sensor_type),
    )
    assert observed() == {
        "DISTANCE",
        "DOOR_STATE",
        "OBSTRUCTION_STATE",
        f"{sensor_type.upper()}_STATE",
    }


@pytest.mark.parametrize(
    ("platform", "entity_type", "value"),
    [
        ("binary_sensor", "motion", "MOTION_STATE"),
        ("binary_sensor", "obstruction", "OBSTRUCTION_STATE"),
        ("binary_sensor", "close_refused", "CLOSE_REFUSED"),
        ("binary_sensor", "motor", "MOTOR_STATE"),
        ("binary_sensor", "button", "BUTTON_STATE"),
        ("binary_sensor", "light_button", "LIGHT_BUTTON_STATE"),
        ("sensor", "openings", "OPENINGS"),
        ("sensor", "paired_devices_total", "PAIRED_TOTAL"),
        ("sensor", "paired_devices_remotes", "PAIRED_REMOTES"),
        ("sensor", "paired_devices_keypads", "PAIRED_KEYPADS"),
        ("sensor", "paired_devices_wall_controls", "PAIRED_WALL_CONTROLS"),
        ("sensor", "paired_devices_accessories", "PAIRED_ACCESSORIES"),
        ("switch", "learn", "LEARN_STATE"),
        ("text_sensor", "battery_state", "BATTERY_STATE"),
        ("number", "opening_duration", "OPENING_DURATION"),
        ("number", "closing_duration", "CLOSING_DURATION"),
        ("number", "rolling_code_counter", "ROLLING_CODE_COUNTER"),
    ],
)
def test_an_entity_observes_its_own_value(
    tmp_path: Path, platform: str, entity_type: str, value: str
) -> None:
    generate_cpp(
        tmp_path, HUB_YAML + ENTITY.format(platform=platform, type=entity_type)
    )
    assert observed() == {value}


def test_manually_operated_observes_its_own_value(tmp_path: Path) -> None:
    generate_cpp(
        tmp_path,
        HUB_YAML
        + ENCODER_YAML
        + ENTITY.format(platform="binary_sensor", type="manually_operated"),
    )
    assert observed() == {"MANUALLY_OPERATED_STATE"}


def test_security_1_has_no_rolling_code_to_observe(tmp_path: Path) -> None:
    generate_cpp(
        tmp_path,
        HUB_YAML
        + "  protocol: secplusv1\n"
        + ENTITY.format(platform="number", type="rolling_code_counter"),
    )
    assert not observed()
