"""Tests for how the LED switch and the beeper feed on vehicle_arriving in generated code."""

from collections.abc import Callable
from pathlib import Path
from unittest.mock import Mock

from esphome.components import rtttl
import pytest

from .conftest import DISTANCE_YAML, HUB_YAML, defines, generate_cpp

BEEPER = """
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
"""
LED = """
switch:
  - platform: ratgdo
    id: led
    type: led
    pin: GPIO13
"""
SENSOR = """
binary_sensor:
  - platform: ratgdo
    id: ratgdo_sensor
    name: Sensor
    type: {binary_sensor_type}
"""
ENTITIES = BEEPER + LED + SENSOR
HUB = HUB_YAML + DISTANCE_YAML

# Vehicle binary sensors configured next to the LED and the beeper; the tests without one use
# a motion sensor
VEHICLE = pytest.param("vehicle_detected", id="vehicle_detected")
ARRIVING = pytest.param("vehicle_arriving", id="vehicle_arriving")


def _generate(tmp_path: Path, binary_sensor_type: str) -> str:
    return generate_cpp(
        tmp_path, HUB + ENTITIES.format(binary_sensor_type=binary_sensor_type)
    )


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
    assert "set_vehicle_arriving_state_publisher(" in main
    assert item in main


def test_no_vehicle_arriving_without_vehicle_sensor(tmp_path: Path) -> None:
    """Without a vehicle sensor nothing adds to vehicle_arriving, which does not exist."""
    main = _generate(tmp_path, "motion")
    assert "set_vehicle_arriving_state_publisher(" not in main
    assert "on_vehicle_arriving(" not in main
    assert "::led->write_state(" not in main


@pytest.mark.parametrize("binary_sensor_type", [VEHICLE, ARRIVING])
def test_vehicle_arriving_one_slot(tmp_path: Path, binary_sensor_type: str) -> None:
    """The binary sensor, LED and beeper share one function, so one slot."""
    _generate(tmp_path, binary_sensor_type)
    assert defines()["RATGDO_VEHICLE_ARRIVING_STATE_OBSERVED"] == "1"


@pytest.mark.parametrize(
    "entity", [pytest.param(LED, id="led"), pytest.param(BEEPER, id="beeper")]
)
def test_vehicle_arriving_slot_for_the_only_one_that_follows_it(
    tmp_path: Path, entity: str
) -> None:
    sensor = SENSOR.format(binary_sensor_type="vehicle_detected")
    generate_cpp(tmp_path, HUB + entity + sensor)
    assert defines()["RATGDO_VEHICLE_ARRIVING_STATE_OBSERVED"] == "1"


def test_vehicle_arriving_no_slot_without_vehicle_sensor(tmp_path: Path) -> None:
    _generate(tmp_path, "motion")
    assert defines()["RATGDO_VEHICLE_ARRIVING_STATE_OBSERVED"] == "0"


@pytest.mark.parametrize("binary_sensor_type", [VEHICLE, ARRIVING])
def test_vehicle_sensor_define(tmp_path: Path, binary_sensor_type: str) -> None:
    """The hub compiles the vehicle sensors in once a vehicle binary sensor is configured."""
    _generate(tmp_path, binary_sensor_type)
    assert "RATGDO_USE_VEHICLE_SENSORS" in defines()


def test_no_vehicle_sensor_define_without_vehicle_sensor(tmp_path: Path) -> None:
    _generate(tmp_path, "motion")
    assert "RATGDO_USE_VEHICLE_SENSORS" not in defines()


def test_beeper_door_action_delayed_one_slot(tmp_path: Path) -> None:
    """The beeper feeds door_action_delayed through one generated function."""
    main = _generate(tmp_path, "motion")
    assert "::beeper->on_door_action_delayed(" in main
    assert defines()["RATGDO_DOOR_ACTION_DELAYED_OBSERVED"] == "1"


COVER = """
cover:
  - platform: ratgdo
    id: door
    name: Door
"""


@pytest.mark.parametrize(
    ("binary_sensor_type", "vehicle_calls"),
    [
        pytest.param("motion", 0, id="cover_only"),
        pytest.param("vehicle_detected", 1, id="vehicle_detected"),
    ],
)
def test_one_function_takes_the_door_state(
    tmp_path: Path, binary_sensor_type: str, vehicle_calls: int
) -> None:
    """It passes it to the cover, and to the hub's vehicle sensors when one is configured."""
    main = generate_cpp(
        tmp_path,
        HUB + COVER + ENTITIES.format(binary_sensor_type=binary_sensor_type),
    )
    assert main.count("->set_door_state_publisher(") == 1
    assert main.count("::door->on_door_state(") == 1
    assert main.count("->door_changed(") == vehicle_calls
    assert defines()["RATGDO_DOOR_STATE_OBSERVED"] == "1"


@pytest.mark.parametrize(
    ("extra_sensor", "vehicle_calls"),
    [
        pytest.param("motion", 0, id="obstruction_only"),
        pytest.param("vehicle_detected", 1, id="vehicle_detected"),
    ],
)
def test_one_function_takes_the_obstruction_state(
    tmp_path: Path, extra_sensor: str, vehicle_calls: int
) -> None:
    """It passes it to the obstruction binary sensor, and to the hub's vehicle sensors when one is configured."""
    obstruction = """
binary_sensor:
  - platform: ratgdo
    id: obst
    name: Obstruction
    type: obstruction
  - platform: ratgdo
    id: other
    name: Other
    type: {extra_sensor}
"""
    main = generate_cpp(
        tmp_path,
        HUB + obstruction.format(extra_sensor=extra_sensor),
    )
    assert main.count("->set_obstruction_state_publisher(") == 1
    assert main.count("::obst->publish_state(") == 1
    assert main.count("->obstruction_changed(") == vehicle_calls
    assert defines()["RATGDO_OBSTRUCTION_STATE_OBSERVED"] == "1"


def test_the_beeper_song_stays_in_flash(tmp_path: Path) -> None:
    """The song is played from flash, with no copy in RAM."""
    main = _generate(tmp_path, "motion")
    assert '.rtttl = ESPHOME_F("alert:d=8,o=5,b=120:a")' in main


def test_the_beeper_rejects_an_id_that_is_no_rtttl(
    refused: Callable[[str], str],
) -> None:
    entities = ENTITIES.replace("rtttl: buzzer", "rtttl: buzzer_out")
    refused(HUB + entities.format(binary_sensor_type="motion"))


def test_the_beeper_requests_the_rtttl_callback(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """ESPHome 2027.1.0 and later have a function for it; the define is left to rtttl."""
    request = Mock()
    monkeypatch.setattr(
        rtttl, "request_finished_playback_listener", request, raising=False
    )
    _generate(tmp_path, "motion")
    request.assert_called_once_with()
    assert "USE_RTTTL_FINISHED_PLAYBACK_CALLBACK" not in defines()


def test_the_beeper_sets_the_rtttl_define_before_2027_1(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delattr(rtttl, "request_finished_playback_listener", raising=False)
    _generate(tmp_path, "motion")
    assert "USE_RTTTL_FINISHED_PLAYBACK_CALLBACK" in defines()
