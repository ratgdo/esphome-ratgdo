"""Config validation of the vehicle sensors, which are worked out from the distance sensor."""

from pathlib import Path

from esphome.config import read_config
from esphome.core import CORE
import pytest

from .conftest import DISTANCE_YAML, HUB_YAML

SENSOR = """
binary_sensor:
  - platform: ratgdo
    name: Sensor
    type: {}
"""


SENSOR_TYPES = pytest.mark.parametrize(
    "sensor_type", ["vehicle_detected", "vehicle_arriving", "vehicle_leaving"]
)


def _accepted(tmp_path: Path, yaml: str) -> bool:
    CORE.config_path = tmp_path / "test.yaml"
    CORE.config_path.write_text(HUB_YAML + yaml)
    return read_config({}) is not None


@SENSOR_TYPES
def test_a_vehicle_sensor_with_the_distance_sensor_is_accepted(
    tmp_path: Path, sensor_type: str
) -> None:
    assert _accepted(tmp_path, SENSOR.format(sensor_type) + DISTANCE_YAML)


@SENSOR_TYPES
def test_a_vehicle_sensor_needs_the_distance_sensor(
    tmp_path: Path, sensor_type: str
) -> None:
    assert not _accepted(tmp_path, SENSOR.format(sensor_type))
