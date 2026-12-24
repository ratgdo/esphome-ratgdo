"""Tests for which hub values get room for a subscriber."""

from pathlib import Path

import pytest

from .conftest import DISTANCE_YAML, HUB_YAML, defines, generate_cpp

SYNC_FAILED = """  on_sync_failed:
    - logger.log: "sync failed"
"""
TWO_SYNC_FAILED = """  on_sync_failed:
    - then:
        - logger.log: "first"
    - then:
        - logger.log: "second"
"""
# Added to the hub: a door encoder, which the manually operated sensor needs
ENCODER_YAML = """  encoder_sensor: encoder
  encoder_pin_a: GPIO18
  encoder_pin_b: GPIO19
sensor:
  - platform: ratgdo
    type: encoder
    id: encoder
    name: Encoder
"""
ENTITY = """
{platform}:
  - platform: ratgdo
    type: {type}
    name: Entity
"""


def observed() -> set[str]:
    """The defines of the values that have a subscriber."""
    return {k for k, v in defines().items() if k.endswith("_OBSERVED") and v == "1"}


def test_nothing_is_observed_without_entities(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert not observed()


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


def test_no_sync_failed_function_without_the_option(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert "RATGDO_USE_ON_SYNC_FAILED" not in defines()


def test_a_second_on_sync_failed_is_rejected(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    with pytest.raises(AssertionError, match="failed validation"):
        generate_cpp(tmp_path, HUB_YAML + TWO_SYNC_FAILED)
    assert "allows only a single automation" in capsys.readouterr().out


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
        "RATGDO_DISTANCE_OBSERVED",
        "RATGDO_DOOR_STATE_OBSERVED",
        f"RATGDO_{sensor_type.upper()}_OBSERVED",
    }


@pytest.mark.parametrize(
    ("platform", "entity_type", "value"),
    [
        ("binary_sensor", "motion", "MOTION_STATE"),
        ("binary_sensor", "obstruction", "OBSTRUCTION_STATE"),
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
    ],
)
def test_an_entity_observes_its_own_value(
    tmp_path: Path, platform: str, entity_type: str, value: str
) -> None:
    generate_cpp(
        tmp_path, HUB_YAML + ENTITY.format(platform=platform, type=entity_type)
    )
    assert observed() == {f"RATGDO_{value}_OBSERVED"}


def test_manually_operated_observes_its_own_value(tmp_path: Path) -> None:
    generate_cpp(
        tmp_path,
        HUB_YAML
        + ENCODER_YAML
        + ENTITY.format(platform="binary_sensor", type="manually_operated"),
    )
    assert observed() == {"RATGDO_MANUALLY_OPERATED_OBSERVED"}
