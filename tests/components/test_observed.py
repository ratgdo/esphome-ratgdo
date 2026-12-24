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
VEHICLE = """
binary_sensor:
  - platform: ratgdo
    type: {type}
    name: Vehicle
"""


def test_nothing_is_observed_without_entities(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    observed = {k: v for k, v in defines().items() if k.endswith("_OBSERVED")}
    assert "RATGDO_SYNC_FAILED_OBSERVED" in observed
    assert set(observed.values()) == {"0"}
    assert defines()["RATGDO_MAX_DOOR_STATE_SUBSCRIBERS"] == "0"


def test_on_sync_failed_is_observed(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + SYNC_FAILED)
    assert defines()["RATGDO_SYNC_FAILED_OBSERVED"] == "1"
    # The hub calls one generated function, which runs the actions when the value is true
    assert "hub->subscribe_sync_failed(esphome__automation_id__fn);" in main
    assert "if (!(state))" in main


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
    generate_cpp(tmp_path, HUB_YAML + DISTANCE_YAML + VEHICLE.format(type=sensor_type))
    observed = {k for k, v in defines().items() if k.endswith("_OBSERVED") and v == "1"}
    assert observed == {
        "RATGDO_DISTANCE_OBSERVED",
        f"RATGDO_{sensor_type.upper()}_OBSERVED",
    }
