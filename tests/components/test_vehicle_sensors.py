"""Config validation of the vehicle sensors, which are worked out from the distance sensor."""

from pathlib import Path

from esphome.config import read_config
from esphome.core import CORE
import pytest

from tests.door_control.door import known_bug

from .conftest import HUB_YAML

SENSOR = """
binary_sensor:
  - platform: ratgdo
    name: Sensor
    type: {}
"""


@known_bug("the config is accepted, and the firmware then does not compile")
@pytest.mark.parametrize(
    "sensor_type", ["vehicle_detected", "vehicle_arriving", "vehicle_leaving"]
)
def test_a_vehicle_sensor_needs_the_distance_sensor(
    tmp_path: Path, sensor_type: str
) -> None:
    CORE.config_path = tmp_path / "test.yaml"
    CORE.config_path.write_text(HUB_YAML + SENSOR.format(sensor_type))
    assert read_config({}) is None
