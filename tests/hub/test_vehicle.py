"""A v32 Disco on dry contact: whether a car is there, from the distance sensor, whether it arrives or
leaves, from the door as well, and what beeps, lights up and moves the door."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
import math
from pathlib import Path

import pytest

from tests.door_control.door import known_bug

from .firmware import HERE, SAVED_MS, boot, build_firmware, command, state

WITHOUT_DETECTED_YAML = """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
  discrete_open_pin: 4
  discrete_close_pin: 5
  discrete_controls: true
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
    name: Target
  - {platform: ratgdo, type: closing_delay, name: Closing delay}
cover:
  - {platform: ratgdo, name: Door}
switch:
  - {platform: ratgdo, type: led, pin: 6, name: LED}
output:
  - {platform: template, id: tone, type: float, write_action: []}
  - platform: ratgdo
    id: beeper
    type: beeper
    rtttl: player
    song: "alert:d=8,o=5,b=120:a,p,a,p,a,p,4b,p"
rtttl:
  - id: player
    output: tone
    on_finished_playback:
      - lambda: id(beeper).finished_playback();
binary_sensor:
  - platform: template
    id: open_limit
  - platform: template
    id: close_limit
  - platform: ratgdo
    type: vehicle_arriving
    name: Arriving
  - platform: ratgdo
    type: vehicle_leaving
    name: Leaving
"""
YAML = (
    WITHOUT_DETECTED_YAML
    + """
  - platform: ratgdo
    type: vehicle_detected
    name: Detected
"""
)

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
SONG_MS = 2250
PRESS_MS = 500
BUTTON_PIN, OPEN_PIN, CLOSE_PIN, LED_PIN = 1, 4, 5, 6


class Garage:
    """The booted firmware, with no car and the door closed unless door_open."""

    def __init__(self, firmware: ctypes.CDLL, *, door_open: bool = False) -> None:
        self.firmware = firmware
        firmware.beeping.restype = ctypes.c_bool
        firmware.vehicle_distance.argtypes = [ctypes.c_float]
        firmware.vehicle_door.argtypes = [ctypes.c_bool, ctypes.c_bool]
        command(firmware, "Target", TARGET_MM)
        firmware.vehicle_door(door_open, not door_open)
        self.wait(2000)

    def wait(self, ms: int) -> Garage:
        self.firmware.fw_run(ms)
        return self

    def readings(self, meters: float, count: int, every_ms: int = READING_MS) -> Garage:
        for _ in range(count):
            self.firmware.vehicle_distance(meters)
            self.wait(every_ms)
        return self

    def closed(self) -> Garage:
        self.firmware.vehicle_door(False, True)
        return self.wait(100)

    def opened(self) -> Garage:
        self.firmware.vehicle_door(False, False)
        self.wait(1000)
        self.firmware.vehicle_door(True, False)
        return self.wait(100)

    def command(self, name: str, value: float = 1) -> Garage:
        command(self.firmware, name, value)
        return self

    def on(self, *pins: int) -> list[bool]:
        return [self.firmware.fw_pin(pin) for pin in pins]

    @property
    def beeping(self) -> bool:
        return self.firmware.beeping()

    def songs_in(self, ms: int) -> int:
        """How often the beeper starts to play."""
        songs, playing = 0, False
        while ms > 0:
            ms -= self.firmware.fw_run(1)
            songs += self.beeping and not playing
            playing = self.beeping
        return songs

    def car_in(self) -> Garage:
        return self.readings(CAR, READINGS_TO_DETECT)

    def car_out(self) -> Garage:
        return self.readings(NO_CAR, READINGS_TO_CLEAR)

    @property
    def detected(self) -> bool:
        return state(self.firmware, "Detected") == 1

    @property
    def shown(self) -> str | None:
        """The one of the two that is on; both never are."""
        states = {
            (False, False): None,
            (True, False): "arriving",
            (False, True): "leaving",
        }
        return states[state(self.firmware, "Arriving"), state(self.firmware, "Leaving")]


@pytest.fixture(scope="module")
def library_without_detected(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(
        WITHOUT_DETECTED_YAML, HERE / "vehicle.cpp", tmp_path_factory.mktemp("arriving")
    )


@pytest.fixture
def garage(firmware: ctypes.CDLL) -> Garage:
    return Garage(firmware)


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
        assert state(firmware, "Target") == TARGET_MM
        assert state(firmware, "Detected") == 0


def test_the_beeper_sounds_once_when_a_car_arrives(garage: Garage) -> None:
    garage.opened()
    assert not garage.beeping
    assert garage.car_in().shown == "arriving"
    assert garage.beeping
    garage.wait(SONG_MS + 100)
    assert garage.songs_in(10_000) == 0


def test_the_led_is_on_while_a_car_arrives(garage: Garage) -> None:
    garage.opened().car_in()
    assert (state(garage.firmware, "LED"), garage.on(LED_PIN)) == (1, [True])
    garage.wait(WINDOW_MS)
    assert garage.shown is None
    assert (state(garage.firmware, "LED"), garage.on(LED_PIN)) == (0, [False])


def test_the_led_can_be_switched(garage: Garage) -> None:
    assert garage.command("LED").on(LED_PIN) == [True]
    assert garage.command("LED", 0).on(LED_PIN) == [False]


def test_the_beeper_repeats_until_the_closing_delay_is_over(garage: Garage) -> None:
    garage.opened().command("Closing delay", 10).command("Door", 0)
    assert garage.songs_in(9900) == 4
    assert garage.on(CLOSE_PIN) == [False]
    garage.wait(200)
    assert garage.on(CLOSE_PIN) == [True]
    garage.wait(SONG_MS)
    assert garage.songs_in(10_000) == 0


def test_an_open_in_the_closing_delay_stops_the_beeper(garage: Garage) -> None:
    garage.opened().command("Closing delay", 10).command("Door", 0).wait(1000)
    assert garage.beeping
    garage.command("Door", 1).wait(100)
    assert not garage.beeping
    garage.wait(10_000)
    assert garage.on(CLOSE_PIN) == [False]


def test_the_closing_delay_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        Garage(firmware).command("Closing delay", 10).wait(SAVED_MS + 2000)
    with boot(library, tmp_path) as firmware:
        garage = Garage(firmware, door_open=True).command("Door", 0).wait(1000)
        assert state(firmware, "Closing delay") == 10
        assert garage.beeping


@pytest.mark.parametrize(
    ("door_open", "position", "pins"),
    [(False, 1, [True, True, False]), (True, 0, [True, False, True])],
    ids=["open", "close"],
)
def test_the_cover_presses_the_button_and_its_own_output(
    firmware: ctypes.CDLL, door_open: bool, position: int, pins: list[bool]
) -> None:
    garage = Garage(firmware, door_open=door_open).command("Door", position).wait(100)
    assert garage.on(BUTTON_PIN, OPEN_PIN, CLOSE_PIN) == pins
    garage.wait(PRESS_MS)
    assert garage.on(BUTTON_PIN, OPEN_PIN, CLOSE_PIN) == [False] * 3


def test_the_cover_shows_the_limit_switches(garage: Garage) -> None:
    assert state(garage.firmware, "Door") == 0
    garage.opened()
    assert state(garage.firmware, "Door") == 1
    garage.closed()
    assert state(garage.firmware, "Door") == 0
