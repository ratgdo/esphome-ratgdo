"""Vehicle sensors: whether a car is there, from the distance sensor, and whether it arrives or leaves,
from the door as well."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
import math
from pathlib import Path

import pytest

from tests.door_control.door import known_bug

from .firmware import boot, build_firmware

DRIVER = Path(__file__).resolve().parent / "vehicle.cpp"

YAML = """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
sensor:
  - platform: vl53l4cx
    id: tof
  - platform: ratgdo
    type: distance
    distance_sensor_id: tof
    name: Distance
number:
  - platform: ratgdo
    type: target_distance_measurement
    id: target
    name: Target
binary_sensor:
  - platform: template
    id: open_limit
  - platform: template
    id: close_limit
  - platform: ratgdo
    type: vehicle_arriving
    id: arriving
    name: Arriving
  - platform: ratgdo
    type: vehicle_leaving
    id: leaving
    name: Leaving
"""
DETECTED_YAML = """
  - platform: ratgdo
    type: vehicle_detected
    id: detected
    name: Detected
"""

TARGET_MM = 2000
# Distances in meters, around the target
CAR, NO_CAR = 1.0, 3.0
READING_MS = 100
# ratgdo.cpp: a car is there with 5% of the last 256 readings in range, and gone after two times 256
# readings at 0%, which is rounded down: up to two of the 256 may still be in range
READINGS_TO_DETECT = 13
READINGS_TO_CLEAR = 256 - 2 + 2 * 256
WINDOW_MS = 300_000
WINDOW_AFTER_CLOSE_MS = 15_000
CLEAR_MS = 60_000
# ESPHome writes what changed to flash once a minute
SAVED_MS = 60_000


class Garage:
    """The booted firmware, with no car and the door closed unless door_open."""

    def __init__(self, firmware: ctypes.CDLL, *, door_open: bool = False) -> None:
        self._fw = firmware
        firmware.vehicle_target.argtypes = [ctypes.c_float]
        firmware.vehicle_distance.argtypes = [ctypes.c_float]
        firmware.vehicle_door.argtypes = [ctypes.c_bool, ctypes.c_bool]
        for name in ("vehicle_arriving", "vehicle_leaving"):
            getattr(firmware, name).restype = ctypes.c_bool
        firmware.vehicle_target(TARGET_MM)
        firmware.vehicle_door(door_open, not door_open)
        self.wait(2000)

    def wait(self, ms: int) -> Garage:
        self._fw.fw_run(ms)
        return self

    def readings(self, meters: float, count: int, every_ms: int = READING_MS) -> Garage:
        for _ in range(count):
            self._fw.vehicle_distance(meters)
            self.wait(every_ms)
        return self

    def closed(self) -> Garage:
        self._fw.vehicle_door(False, True)
        return self.wait(100)

    def opened(self) -> Garage:
        self._fw.vehicle_door(False, False)
        self.wait(1000)
        self._fw.vehicle_door(True, False)
        return self.wait(100)

    def car_in(self) -> Garage:
        return self.readings(CAR, READINGS_TO_DETECT)

    def car_out(self) -> Garage:
        return self.readings(NO_CAR, READINGS_TO_CLEAR)

    @property
    def detected(self) -> bool:
        self._fw.vehicle_detected.restype = ctypes.c_bool
        return self._fw.vehicle_detected()

    @property
    def shown(self) -> str | None:
        """The one of the two that is on; both never are."""
        states = {
            (False, False): None,
            (True, False): "arriving",
            (False, True): "leaving",
        }
        return states[self._fw.vehicle_arriving(), self._fw.vehicle_leaving()]


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(
        YAML + DETECTED_YAML, DRIVER, tmp_path_factory.mktemp("vehicle")
    )


@pytest.fixture(scope="module")
def library_without_detected(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(YAML, DRIVER, tmp_path_factory.mktemp("arriving"))


@pytest.fixture
def garage(library: Path, tmp_path: Path) -> Iterator[Garage]:
    with boot(library, tmp_path) as firmware:
        yield Garage(firmware)


@pytest.fixture
def garage_without_detected(
    library_without_detected: Path, tmp_path: Path
) -> Iterator[Garage]:
    with boot(library_without_detected, tmp_path) as firmware:
        yield Garage(firmware)


def test_nothing_is_there_after_boot(garage: Garage) -> None:
    assert not garage.detected
    assert garage.shown is None


def test_a_car_is_there_after_5_percent_of_the_readings(garage: Garage) -> None:
    garage.readings(CAR, READINGS_TO_DETECT - 1)
    assert not garage.detected
    garage.readings(CAR, 1)
    assert garage.detected


def test_a_reading_at_the_target_is_in_range(garage: Garage) -> None:
    garage.readings(2.0, READINGS_TO_DETECT)
    assert garage.detected


def test_the_car_is_gone_after_long_enough_without_it(
    garage: Garage,
) -> None:
    garage.car_in()
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 1)
    assert garage.detected
    garage.readings(NO_CAR, 1)
    assert not garage.detected


def test_a_car_seen_again_starts_the_wait_over(garage: Garage) -> None:
    garage.car_in()
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 10).readings(CAR, 3)
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 1)
    assert garage.detected


def test_two_stray_readings_do_not_start_the_wait_over(garage: Garage) -> None:
    garage.car_in().readings(NO_CAR, READINGS_TO_CLEAR - 3).readings(CAR, 2)
    assert garage.detected
    garage.readings(NO_CAR, 1)
    assert not garage.detected


def test_no_target_in_view_is_out_of_range(garage: Garage) -> None:
    garage.car_in().readings(math.nan, READINGS_TO_CLEAR)
    assert not garage.detected


def test_a_car_seen_after_the_door_opened_arrives_for_a_minute(garage: Garage) -> None:
    garage.opened().car_in()
    assert garage.shown == "arriving"
    garage.wait(CLEAR_MS - 2 * READING_MS)
    assert garage.shown == "arriving"
    garage.wait(3 * READING_MS)
    assert garage.shown is None
    assert garage.detected


def test_a_car_gone_after_the_door_opened_leaves_for_a_minute(garage: Garage) -> None:
    garage.car_in().opened().car_out()
    assert garage.shown == "leaving"
    garage.wait(CLEAR_MS - 2 * READING_MS)
    assert garage.shown == "leaving"
    garage.wait(3 * READING_MS)
    assert garage.shown is None


def test_a_car_seen_with_the_door_closed_does_not_arrive(garage: Garage) -> None:
    garage.car_in()
    assert garage.detected
    assert garage.shown is None


def test_a_car_seen_long_after_the_door_opened_does_not_arrive(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS).car_in()
    assert garage.detected
    assert garage.shown is None


def test_a_car_seen_just_before_the_window_ends_arrives(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS - 4000).car_in()
    assert garage.shown == "arriving"


def test_a_door_that_moves_again_does_not_start_the_window_over(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS // 2).opened().wait(WINDOW_MS // 2).car_in()
    assert garage.detected
    assert garage.shown is None


def test_a_door_that_only_closes_does_not_start_a_window(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS).closed().car_in()
    assert garage.detected
    assert garage.shown is None


def test_a_door_found_open_at_boot_does_not_start_a_window(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        garage = Garage(firmware, door_open=True).car_in()
        assert garage.detected
        assert garage.shown is None


def test_a_car_that_leaves_and_comes_back_arrives(garage: Garage) -> None:
    garage.car_in().opened().car_out()
    assert garage.shown == "leaving"
    garage.car_in()
    assert garage.shown == "arriving"


def test_a_car_that_comes_and_goes_again_leaves(garage: Garage) -> None:
    garage.opened().car_in().car_out()
    assert garage.shown == "leaving"


def test_a_car_seen_right_after_the_door_closed_arrives(garage: Garage) -> None:
    garage.opened().closed().wait(WINDOW_AFTER_CLOSE_MS - 2000).car_in()
    assert garage.shown == "arriving"


def test_a_car_seen_later_after_the_door_closed_does_not_arrive(garage: Garage) -> None:
    garage.opened().closed().wait(WINDOW_AFTER_CLOSE_MS).car_in()
    assert garage.detected
    assert garage.shown is None


def test_a_car_seen_with_the_door_closed_again_ends_the_window(garage: Garage) -> None:
    garage.opened().closed().readings(CAR, READINGS_TO_DETECT, every_ms=10)
    assert garage.shown == "arriving"
    # Gone well within the time after the door closed, so only the end of the window rules it out
    garage.readings(NO_CAR, READINGS_TO_CLEAR, every_ms=10)
    assert not garage.detected
    assert garage.shown == "arriving"


@known_bug(
    "the short window after the door closed also ends that of a door opened again"
)
def test_a_door_opened_again_right_after_it_closed_starts_a_full_window(
    garage: Garage,
) -> None:
    garage.opened().closed().opened().wait(WINDOW_AFTER_CLOSE_MS).car_in()
    assert garage.shown == "arriving"


@known_bug("arriving and leaving are only worked out for a vehicle_detected sensor")
def test_arriving_works_without_a_vehicle_detected_sensor(
    garage_without_detected: Garage,
) -> None:
    garage_without_detected.opened().car_in()
    assert garage_without_detected.shown == "arriving"


@known_bug("arriving and leaving are only worked out for a vehicle_detected sensor")
def test_leaving_works_without_a_vehicle_detected_sensor(
    garage_without_detected: Garage,
) -> None:
    garage_without_detected.car_in().opened().car_out()
    assert garage_without_detected.shown == "leaving"


def test_the_target_survives_a_restart_and_the_car_is_looked_for_again(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        Garage(firmware).car_in().wait(SAVED_MS)
    with boot(library, tmp_path) as firmware:
        assert firmware.vehicle_target_mm() == TARGET_MM
        assert not firmware.vehicle_detected()
