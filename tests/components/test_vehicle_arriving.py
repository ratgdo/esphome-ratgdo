"""Tests for how the LED switch and the beeper feed on vehicle_arriving in generated code."""

from pathlib import Path

from esphome.__main__ import generate_cpp_contents
from esphome.config import read_config
from esphome.core import CORE
import pytest

COMPONENTS = Path(__file__).parents[2] / "components"

CONFIG = f"""
esphome:
  name: test
esp32:
  board: esp32dev
  framework:
    type: esp-idf
external_components:
  - source:
      type: local
      path: {COMPONENTS}
logger:
ratgdo:
  id: hub
  output_gdo_pin: GPIO17
  input_gdo_pin: GPIO21
  input_obst_pin:
    number: GPIO4
    inverted: true
    mode: INPUT_PULLUP
output:
  - platform: ledc
    id: buzzer_out
    pin: GPIO26
  - platform: ratgdo
    id: beeper
    type: beeper
    rtttl: buzzer
    song: "alert:d=8,o=5,b=120:a"
rtttl:
  id: buzzer
  output: buzzer_out
switch:
  - platform: ratgdo
    id: led
    type: led
    pin: GPIO13
binary_sensor:
  - platform: ratgdo
    id: sensor
    name: Sensor
    type: {{binary_sensor_type}}
"""

# Vehicle binary sensors configured next to the LED and the beeper; the tests without one use
# a motion sensor
VEHICLE = pytest.param("vehicle_detected", id="vehicle_detected")
ARRIVING = pytest.param("vehicle_arriving", id="vehicle_arriving")


def _generate(tmp_path: Path, binary_sensor_type: str) -> str:
    path = tmp_path / "test.yaml"
    path.write_text(CONFIG.format(binary_sensor_type=binary_sensor_type))
    CORE.config_path = path
    CORE.config = read_config({})
    assert CORE.config is not None, "the test config failed validation"
    generate_cpp_contents(CORE.config)
    return CORE.cpp_global_section + CORE.cpp_main_section


def _defines() -> dict[str, str | None]:
    """Each define's value as written in defines.h (None for a bare define)."""
    return {
        define.name: None if define.value is None else str(define.value)
        for define in CORE.defines
    }


@pytest.mark.parametrize("binary_sensor_type", [VEHICLE, ARRIVING])
@pytest.mark.parametrize(
    "item",
    [
        pytest.param("::led->write_state(", id="led"),
        pytest.param("::beeper->on_vehicle_arriving(", id="beeper"),
    ],
)
def test_entities_follow_vehicle_arriving(
    tmp_path: Path, binary_sensor_type: str, item: str
) -> None:
    """With a vehicle sensor the LED and the beeper add to the vehicle_arriving function."""
    main = _generate(tmp_path, binary_sensor_type)
    assert "set_vehicle_arriving_publisher(" in main
    assert item in main


def test_no_vehicle_arriving_without_vehicle_sensor(tmp_path: Path) -> None:
    """Without a vehicle sensor nothing adds to vehicle_arriving, which does not exist."""
    main = _generate(tmp_path, "motion")
    assert "set_vehicle_arriving_publisher(" not in main
    assert "on_vehicle_arriving(" not in main
    assert "::led->write_state(" not in main


@pytest.mark.parametrize("binary_sensor_type", [VEHICLE, ARRIVING])
def test_vehicle_arriving_one_slot(tmp_path: Path, binary_sensor_type: str) -> None:
    """The binary sensor, LED and beeper share one function, so one slot."""
    _generate(tmp_path, binary_sensor_type)
    assert _defines()["RATGDO_MAX_VEHICLE_ARRIVING_SUBSCRIBERS"] == "1"


def test_vehicle_arriving_no_slot_without_vehicle_sensor(tmp_path: Path) -> None:
    _generate(tmp_path, "motion")
    assert _defines()["RATGDO_MAX_VEHICLE_ARRIVING_SUBSCRIBERS"] == "0"


@pytest.mark.parametrize("binary_sensor_type", [VEHICLE, ARRIVING])
def test_vehicle_sensor_define(tmp_path: Path, binary_sensor_type: str) -> None:
    """The hub compiles the vehicle sensors in once a vehicle binary sensor is configured."""
    _generate(tmp_path, binary_sensor_type)
    assert "RATGDO_USE_VEHICLE_SENSORS" in _defines()


def test_no_vehicle_sensor_define_without_vehicle_sensor(tmp_path: Path) -> None:
    _generate(tmp_path, "motion")
    assert "RATGDO_USE_VEHICLE_SENSORS" not in _defines()


def test_beeper_door_action_delayed_one_slot(tmp_path: Path) -> None:
    """The beeper feeds door_action_delayed through one generated function."""
    main = _generate(tmp_path, "motion")
    assert "::beeper->on_door_action_delayed(" in main
    assert _defines()["RATGDO_MAX_DOOR_ACTION_DELAYED_SUBSCRIBERS"] == "1"
