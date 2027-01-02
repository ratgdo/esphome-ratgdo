"""A v32 Disco on dry contact: whether a car is there, from the distance sensor, whether it arrives or
leaves, from the door as well, and what beeps, lights up and moves the door."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
import math
from pathlib import Path

import pytest

from .firmware import (
    DISTANCE_YAML,
    HERE,
    HUB_YAML,
    OPENING,
    SAVED_MS,
    STOPPED,
    Board,
    boot,
    build_firmware,
)

WITHOUT_DETECTED_YAML = (
    HUB_YAML
    + """\
  protocol: drycontact
  discrete_open_pin: 4
  discrete_close_pin: 5
  discrete_controls: true
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
"""
    + DISTANCE_YAML
    + """
number:
  - platform: ratgdo
    type: target_distance_measurement
    name: Target
  - {platform: ratgdo, type: closing_delay, name: Closing delay}
select:
  - {platform: ratgdo, type: log_level, name: Log level}
cover:
  - {platform: ratgdo, name: Door}
switch:
  - {platform: ratgdo, type: led, pin: 6, name: LED}
  - {platform: ratgdo, type: led, pin: 7, id: laser, name: Laser}
  - platform: template  # as in the board YAMLs
    name: Laser on arrival
    optimistic: true
    restore_mode: RESTORE_DEFAULT_ON
    on_state:
      - lambda: id(laser).set_on_arrival(x);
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
)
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
# hub_vehicle.cpp: a car is there with 5% of the last 256 readings in range, and gone after
# OFF_SAMPLES_JITTERY out of range readings. Once the door opened OFF_SAMPLES_DEFAULT are enough, unless the noise
# was measured then
READINGS_TO_DETECT = 13
READINGS_TO_CLEAR = 768
READINGS_TO_LEAVE = 256
OFF_IN_RANGE_PENALTY = 20
WINDOW_MS = 300_000
WINDOW_AFTER_CLOSE_MS = 15_000
CLEAR_MS = 60_000
OFF_HOLD_MS = 3_000
SONG_MS = 2250  # the notes and pauses of the song above
PRESS_MS = 500
BUTTON_PIN, OPEN_PIN, CLOSE_PIN, LED_PIN, LASER_PIN = 1, 4, 5, 6, 7


class Garage(Board):
    """The booted firmware, with no car and the door closed unless door_open."""

    def __init__(self, firmware: ctypes.CDLL, *, door_open: bool = False) -> None:
        super().__init__(firmware)
        firmware.beeping.restype = ctypes.c_bool
        firmware.vehicle_door.argtypes = [ctypes.c_bool, ctypes.c_bool]
        firmware.vehicle_obstruct.argtypes = [ctypes.c_bool]
        self.command("Target", TARGET_MM)
        firmware.vehicle_door(door_open, not door_open)
        self.wait(2000)

    def readings(self, meters: float, count: int, every_ms: int = READING_MS) -> Garage:
        for _ in range(count):
            self.distance(meters).wait(every_ms)
        return self

    def closed(self) -> Garage:
        self.firmware.vehicle_door(False, True)
        return self.wait(100)

    def opened(self) -> Garage:
        self.firmware.vehicle_door(False, False)
        self.wait(1000)
        self.firmware.vehicle_door(True, False)
        return self.wait(100)

    def closes_after(self, seconds: int) -> Garage:
        return self.command("Closing delay", seconds).command("Door", 0)

    @property
    def pressed(self) -> set[int]:
        """The outputs to the opener that are on."""
        return {pin for pin in (BUTTON_PIN, OPEN_PIN, CLOSE_PIN) if self.pin(pin)}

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
        return self.readings(NO_CAR, READINGS_TO_LEAVE)

    def obstruct(self, obstructed: bool) -> Garage:
        self.firmware.vehicle_obstruct(obstructed)
        return self.wait(100)

    def parked(self, dropouts: int = 0) -> Garage:
        """Fill the 256 readings with a parked car that is missed `dropouts` times: two changes each."""
        self.readings(CAR, 256 - 2 * dropouts, every_ms=1)
        for _ in range(dropouts):
            self.readings(NO_CAR, 1, every_ms=1).readings(CAR, 1, every_ms=1)
        return self

    def stays_for(self, misses: int) -> bool:
        """Whether the car is gone at exactly the last of the out of range readings."""
        self.readings(NO_CAR, misses - 1, every_ms=1)
        there = self.detected
        self.readings(NO_CAR, 1, every_ms=1)
        return there and not self.detected

    @property
    def detected(self) -> bool:
        return self.shown("Detected") == 1

    @property
    def vehicle(self) -> str | None:
        """The one of arriving and leaving that is on; both never are."""
        states = {
            (False, False): None,
            (True, False): "arriving",
            (False, True): "leaving",
        }
        return states[self.shown("Arriving"), self.shown("Leaving")]


@pytest.fixture(scope="module")
def library_without_detected(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(
        WITHOUT_DETECTED_YAML, HERE / "disco.cpp", tmp_path_factory.mktemp("arriving")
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
    assert garage.vehicle is None


def test_a_car_is_there_after_5_percent_of_the_readings(garage: Garage) -> None:
    garage.readings(CAR, READINGS_TO_DETECT - 1)
    assert not garage.detected
    garage.readings(CAR, 1)
    assert garage.detected


def test_a_reading_at_the_target_is_in_range(garage: Garage) -> None:
    garage.readings(2.0, READINGS_TO_DETECT)
    assert garage.detected


def test_a_reading_beyond_the_target_is_out_of_range(garage: Garage) -> None:
    garage.readings(2.001, READINGS_TO_DETECT)
    assert not garage.detected


def test_a_new_target_counts_from_the_next_reading(garage: Garage) -> None:
    garage.readings(NO_CAR, READINGS_TO_DETECT).command("Target", 3000)
    garage.readings(NO_CAR, READINGS_TO_DETECT - 1)
    assert not garage.detected
    garage.readings(NO_CAR, 1)
    assert garage.detected


def test_the_car_is_gone_after_long_enough_without_it(
    garage: Garage,
) -> None:
    garage.car_in()
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 1)
    assert garage.detected
    garage.readings(NO_CAR, 1)
    assert not garage.detected


@pytest.mark.parametrize(
    ("level", "logged"),
    [(0, [False] * 3), (1, [True, False, False]), (2, [True] * 3)],
    ids=["normal", "verbose", "verbose-with-distance"],
)
def test_the_readings_are_logged_only_at_the_distance_level(
    garage: Garage, capfd: pytest.CaptureFixture[str], level: int, logged: list[bool]
) -> None:
    lines = (
        "Presence change: detected=1",
        "pct_in_range: 5 (13/256)",
        "Off counter: 1",
    )
    garage.command("Log level", level).car_in().car_out()
    out = capfd.readouterr().out
    assert [line in out for line in lines] == logged


def test_a_car_seen_again_starts_the_wait_over(garage: Garage) -> None:
    garage.car_in()
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 10)
    garage.readings(CAR, READINGS_TO_CLEAR // OFF_IN_RANGE_PENALTY)
    garage.readings(NO_CAR, READINGS_TO_CLEAR - 1)
    assert garage.detected


def test_two_stray_readings_do_not_start_the_wait_over(garage: Garage) -> None:
    garage.car_in().readings(NO_CAR, READINGS_TO_CLEAR - 3).readings(CAR, 2)
    assert garage.detected
    garage.readings(NO_CAR, 2 * OFF_IN_RANGE_PENALTY + 2)
    assert garage.detected
    garage.readings(NO_CAR, 1)
    assert not garage.detected


@pytest.mark.parametrize(
    ("dropouts", "misses"),
    [
        pytest.param(0, 60, id="smooth"),
        pytest.param(1, 60, id="smooth_at_most"),
        pytest.param(2, 256, id="default_at_least"),
        pytest.param(4, 256, id="default_at_most"),
        pytest.param(5, 768, id="jittery"),
    ],
)
def test_pre_movement_noise_selects_departure_tier(
    garage: Garage, dropouts: int, misses: int
) -> None:
    garage.parked(dropouts).opened()
    assert garage.stays_for(misses)
    assert garage.vehicle == "leaving"


def test_opening_before_a_full_history_keeps_the_default(garage: Garage) -> None:
    garage.readings(CAR, 100, every_ms=1).opened()
    assert garage.stays_for(256)


def test_a_stopped_door_that_opens_measures_the_noise(garage: Garage) -> None:
    garage.firmware.vehicle_door(False, False)
    garage.wait(1000).firmware.vehicle_door_stop()
    garage.wait(30_000)
    assert garage.firmware.door_state() == STOPPED
    garage.parked().firmware.vehicle_door_open()
    garage.wait(1000)
    assert garage.firmware.door_state() == OPENING
    assert garage.stays_for(60)


@pytest.mark.parametrize(
    ("dropout", "misses"),
    [
        pytest.param(59, 60, id="too_short_to_clear_the_car"),
        pytest.param(60, 256, id="long_enough_to_clear_the_car"),
    ],
)
def test_a_long_dropout_before_the_door_opens_is_not_smooth(
    garage: Garage, dropout: int, misses: int
) -> None:
    garage.parked().readings(NO_CAR, dropout, every_ms=1)
    garage.readings(CAR, 20, every_ms=1).opened()
    assert garage.stays_for(misses)


def test_readings_missed_before_the_door_opens_do_not_count(garage: Garage) -> None:
    garage.parked().readings(NO_CAR, 50, every_ms=1).opened()
    assert garage.stays_for(60)


def test_readings_missed_before_an_opening_without_a_full_history_do_not_count(
    garage: Garage,
) -> None:
    garage.car_in().readings(NO_CAR, 100, every_ms=1).opened()
    assert garage.stays_for(READINGS_TO_LEAVE)


def test_readings_missed_before_a_door_left_open_closes_do_not_count(
    garage: Garage,
) -> None:
    garage.parked().opened().wait(WINDOW_MS).readings(NO_CAR, 100, every_ms=1)
    garage.firmware.vehicle_door(False, False)
    garage.wait(500)
    assert garage.stays_for(60)
    assert garage.vehicle == "leaving"


def test_readings_missed_before_a_door_goes_straight_to_open_do_not_count(
    garage: Garage,
) -> None:
    garage.car_in().readings(NO_CAR, 500, every_ms=1)
    garage.firmware.vehicle_door(True, False)
    garage.wait(500)
    assert garage.stays_for(READINGS_TO_LEAVE)


def test_a_reading_in_range_never_clears_the_car(garage: Garage) -> None:
    """The broken beam lowers the limit below what is already counted."""
    garage.parked().opened().readings(NO_CAR, 50, every_ms=1).obstruct(True)
    garage.readings(CAR, 1, every_ms=1)
    assert garage.detected


def test_a_jittery_car_leaves_despite_stray_readings(garage: Garage) -> None:
    garage.parked(dropouts=6).opened()
    for _ in range(9):
        garage.readings(NO_CAR, 99, every_ms=1).readings(CAR, 1, every_ms=1)
    # Each round counts 99 - 20
    assert garage.stays_for(768 - 9 * 79)


def test_a_car_in_a_tenth_of_the_readings_stays(garage: Garage) -> None:
    garage.parked().opened()
    for _ in range(100):
        garage.readings(NO_CAR, 9, every_ms=1).readings(CAR, 1, every_ms=1)
    assert garage.detected


def test_obstruction_fast_tracks_departure(garage: Garage) -> None:
    garage.parked().opened().obstruct(True).obstruct(False)
    assert garage.stays_for(20)


def test_obstruction_timeout_expires_while_vehicle_stays_detected(
    garage: Garage,
) -> None:
    garage.parked().opened().obstruct(True).obstruct(False).wait(15_000)
    assert garage.stays_for(60)


@pytest.mark.parametrize(
    "dropouts", [pytest.param(0, id="smooth"), pytest.param(5, id="jittery")]
)
def test_a_car_that_stayed_is_kept_longest_after_the_door_closed(
    garage: Garage, dropouts: int
) -> None:
    garage.parked(dropouts).opened().closed().wait(WINDOW_AFTER_CLOSE_MS).obstruct(True)
    assert garage.stays_for(READINGS_TO_CLEAR)
    assert garage.vehicle is None


def test_a_beam_broken_after_the_car_arrived_does_not_clear_it_faster(
    garage: Garage,
) -> None:
    garage.opened().car_in().obstruct(True).obstruct(False)
    assert garage.stays_for(256)


def test_arrival_does_not_inherit_empty_garage_noise_or_arrival_obstruction(
    garage: Garage,
) -> None:
    garage.readings(NO_CAR, 256, every_ms=1).opened()
    garage.obstruct(True).car_in().obstruct(False)
    assert garage.detected
    assert garage.vehicle == "arriving"

    # Brief dropouts (20 or 60 samples) after arrival must not cause a spurious leaving event
    garage.readings(NO_CAR, 255, every_ms=1)
    assert garage.detected
    assert garage.vehicle == "arriving"
    garage.readings(NO_CAR, 1, every_ms=1)
    assert not garage.detected


def test_off_hold_prevents_immediate_bounce_back_to_detected(garage: Garage) -> None:
    garage.parked().opened().readings(NO_CAR, 60, every_ms=1)
    assert not garage.detected
    # Brief in-range samples during the 3 s hold do not flip back to detected
    garage.readings(CAR, 20, every_ms=1)
    assert not garage.detected
    # An out-of-range reading after the hold expires must not re-detect from stale hold bits
    garage.wait(OFF_HOLD_MS).readings(NO_CAR, 1, every_ms=1)
    assert not garage.detected
    garage.readings(CAR, 1, every_ms=1)
    assert garage.detected


def test_no_target_in_view_is_out_of_range(garage: Garage) -> None:
    garage.car_in().readings(math.nan, READINGS_TO_CLEAR)
    assert not garage.detected


def test_out_of_bounds_4500_empty_floor_arrival_and_departure(garage: Garage) -> None:
    """Installs that cannot see the floor (NaN -> 4500 mm) still detect arrival and dynamic departure."""
    # Empty garage reading NaN (4500 mm) before door opens
    garage.readings(math.nan, 256, every_ms=1).opened()
    garage.obstruct(True).car_in().obstruct(False)
    assert garage.detected
    assert garage.vehicle == "arriving"

    # Car parks cleanly; door closes, then later opens for departure into NaN (4500 mm)
    garage.closed().readings(CAR, 256, every_ms=1).opened()
    garage.obstruct(True).obstruct(False)
    garage.readings(math.nan, 19, every_ms=1)
    assert garage.detected
    garage.readings(math.nan, 1, every_ms=1)
    assert not garage.detected
    assert garage.vehicle == "leaving"


def test_a_sensor_that_stopped_answering_keeps_the_car(garage: Garage) -> None:
    """It reads as no target in view, but has a warning."""
    garage.car_in()
    garage.firmware.vehicle_sensor_fails()
    garage.readings(math.nan, READINGS_TO_CLEAR)
    assert garage.detected


def test_a_car_seen_after_the_door_opened_arrives_for_a_minute(garage: Garage) -> None:
    garage.opened().car_in()
    assert garage.vehicle == "arriving"
    garage.wait(CLEAR_MS - 2 * READING_MS)
    assert garage.vehicle == "arriving"
    garage.wait(3 * READING_MS)
    assert garage.vehicle is None
    assert garage.detected


def test_a_car_that_stays_in_view_arrives_for_no_longer(garage: Garage) -> None:
    garage.opened().car_in().readings(CAR, CLEAR_MS // READING_MS + 1)
    assert garage.vehicle is None


def test_a_car_gone_after_the_door_opened_leaves_for_a_minute(garage: Garage) -> None:
    garage.car_in().opened().car_out()
    assert garage.vehicle == "leaving"
    garage.wait(CLEAR_MS - 2 * READING_MS)
    assert garage.vehicle == "leaving"
    garage.wait(3 * READING_MS)
    assert garage.vehicle is None


def test_a_car_seen_with_the_door_closed_does_not_arrive(garage: Garage) -> None:
    garage.car_in()
    assert garage.detected
    assert garage.vehicle is None


def test_a_car_seen_long_after_the_door_opened_does_not_arrive(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS).car_in()
    assert garage.detected
    assert garage.vehicle is None


def test_a_car_seen_just_before_the_window_ends_arrives(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS - 4000).car_in()
    assert garage.vehicle == "arriving"


def test_a_door_that_moves_again_does_not_start_the_window_over(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS // 2).opened().wait(WINDOW_MS // 2).car_in()
    assert garage.detected
    assert garage.vehicle is None


def test_a_door_that_moves_after_the_window_ended_starts_a_new_one(
    garage: Garage,
) -> None:
    garage.opened().wait(WINDOW_MS).opened().car_in()
    assert garage.vehicle == "arriving"


def test_a_door_that_only_closes_does_not_start_a_window(garage: Garage) -> None:
    garage.opened().wait(WINDOW_MS).closed().car_in()
    assert garage.detected
    assert garage.vehicle is None


def test_a_door_found_open_at_boot_does_not_start_a_window(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        garage = Garage(firmware, door_open=True).car_in()
        assert garage.detected
        assert garage.vehicle is None


def test_a_car_that_leaves_and_comes_back_arrives(garage: Garage) -> None:
    garage.car_in().opened().car_out()
    assert garage.vehicle == "leaving"
    garage.wait(OFF_HOLD_MS).car_in()
    assert garage.vehicle == "arriving"


def test_a_car_that_comes_and_goes_again_leaves(garage: Garage) -> None:
    garage.opened().car_in().car_out()
    assert garage.vehicle == "leaving"


def test_a_car_seen_right_after_the_door_closed_arrives(garage: Garage) -> None:
    garage.opened().closed().wait(WINDOW_AFTER_CLOSE_MS - 2000).car_in()
    assert garage.vehicle == "arriving"


def test_a_car_seen_later_after_the_door_closed_does_not_arrive(garage: Garage) -> None:
    garage.opened().closed().wait(WINDOW_AFTER_CLOSE_MS).car_in()
    assert garage.detected
    assert garage.vehicle is None


def test_a_car_seen_with_the_door_closed_again_ends_the_window(garage: Garage) -> None:
    garage.opened().closed().readings(CAR, READINGS_TO_DETECT, every_ms=10)
    assert garage.vehicle == "arriving"
    # Gone well within the time after the door closed, so only the end of the window rules it out
    garage.readings(NO_CAR, READINGS_TO_CLEAR, every_ms=10)
    assert not garage.detected
    assert garage.vehicle == "arriving"


def test_a_door_opened_again_right_after_it_closed_starts_a_full_window(
    garage: Garage,
) -> None:
    garage.opened().closed().opened().wait(WINDOW_AFTER_CLOSE_MS).car_in()
    assert garage.vehicle == "arriving"


def test_a_door_that_goes_straight_to_open_starts_a_full_window(garage: Garage) -> None:
    garage.opened().closed()
    garage.firmware.vehicle_door(True, False)
    garage.wait(WINDOW_AFTER_CLOSE_MS).car_in()
    assert garage.vehicle == "arriving"


def test_arriving_works_without_a_vehicle_detected_sensor(
    garage_without_detected: Garage,
) -> None:
    garage_without_detected.opened().car_in()
    assert garage_without_detected.vehicle == "arriving"


def test_leaving_works_without_a_vehicle_detected_sensor(
    garage_without_detected: Garage,
) -> None:
    garage_without_detected.car_in().opened().car_out()
    assert garage_without_detected.vehicle == "leaving"


def test_the_target_survives_a_restart_and_the_car_is_looked_for_again(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        Garage(firmware).car_in().wait(SAVED_MS)
    with boot(library, tmp_path) as firmware:
        board = Board(firmware)
        assert board.shown("Target") == TARGET_MM
        assert board.shown("Detected") == 0


def test_a_saved_closed_does_not_show_between_the_limits(
    library: Path, tmp_path: Path
) -> None:
    """The door was moved while ratgdo was off: no limit switch reports it."""
    with boot(library, tmp_path) as firmware:
        assert Garage(firmware).wait(SAVED_MS).shown("Door") == 0
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).wait(2000).shown("Door") == 1


def test_the_beeper_sounds_once_when_a_car_arrives(garage: Garage) -> None:
    garage.opened()
    assert not garage.beeping
    assert garage.car_in().vehicle == "arriving"
    assert garage.beeping
    garage.wait(SONG_MS + 100)
    assert garage.songs_in(10_000) == 0


def test_the_led_is_on_while_a_car_arrives(garage: Garage) -> None:
    garage.opened().car_in()
    assert (garage.shown("LED"), garage.pin(LED_PIN)) == (1, True)
    garage.wait(CLEAR_MS + READING_MS)
    assert garage.vehicle is None
    assert (garage.shown("LED"), garage.pin(LED_PIN)) == (0, False)


def test_the_laser_lights_on_arrival_by_default(garage: Garage) -> None:
    assert garage.shown("Laser on arrival") == 1
    garage.opened().car_in()
    assert garage.pin(LASER_PIN)
    garage.wait(CLEAR_MS + READING_MS)
    assert not garage.pin(LASER_PIN)


def test_the_laser_stays_off_on_arrival_when_told_so(garage: Garage) -> None:
    garage.command("Laser on arrival", 0).opened().car_in()
    assert garage.vehicle == "arriving"
    # The LED has no such setting
    assert (garage.pin(LASER_PIN), garage.pin(LED_PIN)) == (False, True)


def test_a_laser_switched_on_by_hand_stays_on_after_an_arrival(garage: Garage) -> None:
    garage.command("Laser on arrival", 0).opened().car_in()
    garage.command("Laser", 1).wait(CLEAR_MS + READING_MS)
    assert garage.vehicle is None
    assert (garage.shown("Laser"), garage.pin(LASER_PIN)) == (1, True)


def test_a_laser_lit_by_an_arrival_goes_off_with_it_when_the_setting_changes(
    garage: Garage,
) -> None:
    garage.opened().car_in().command("Laser on arrival", 0)
    assert garage.pin(LASER_PIN)
    garage.wait(CLEAR_MS + READING_MS)
    assert not garage.pin(LASER_PIN)


def test_laser_on_arrival_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        Garage(firmware).command("Laser on arrival", 0).wait(SAVED_MS)
    with boot(library, tmp_path) as firmware:
        garage = Garage(firmware)
        assert garage.shown("Laser on arrival") == 0
        assert not garage.opened().car_in().pin(LASER_PIN)


def test_the_led_can_be_switched(garage: Garage) -> None:
    assert garage.command("LED").pin(LED_PIN)
    assert not garage.command("LED", 0).pin(LED_PIN)


def test_the_led_is_off_after_a_restart(library: Path, tmp_path: Path) -> None:
    """An ESP32 keeps the level of a pin over a restart that does not cut the power."""
    with boot(library, tmp_path, high=[LED_PIN]) as firmware:
        garage = Garage(firmware)
        assert (garage.shown("LED"), garage.pin(LED_PIN)) == (0, False)


def test_the_beeper_repeats_until_the_closing_delay_is_over(garage: Garage) -> None:
    garage.opened().closes_after(10)
    assert garage.songs_in(9900) == 4  # one every SONG_MS + 500 ms
    assert not garage.pressed
    garage.wait(200)
    assert garage.pressed == {BUTTON_PIN, CLOSE_PIN}
    garage.wait(SONG_MS)
    assert garage.songs_in(10_000) == 0


@pytest.mark.parametrize(
    ("delay", "songs"), [(11, 0), (20, 1)], ids=["delay_over", "delay_still_on"]
)
def test_a_song_due_right_after_the_closing_delay_is_not_started(
    garage: Garage, delay: int, songs: int
) -> None:
    """The fifth song is due after 11.3 s. The loop is late, so one pass finds both it and the end of
    an 11 s delay due; in a longer delay the song starts."""
    garage.opened().closes_after(delay).wait(10_900)
    garage.firmware.loop_blocked_for(400)
    assert garage.songs_in(1000) == songs


def test_an_open_in_the_closing_delay_stops_the_beeper(garage: Garage) -> None:
    garage.opened().closes_after(10).wait(1000)
    assert garage.beeping
    garage.command("Door", 1).wait(100)
    assert not garage.beeping
    garage.wait(10_000 - 1000)
    assert not garage.pressed


def test_an_open_between_two_songs_stops_the_beeper(garage: Garage) -> None:
    garage.opened().closes_after(10).wait(SONG_MS + 100)
    assert not garage.beeping
    garage.command("Door", 1)
    assert garage.songs_in(10_000) == 0


def test_the_closing_delay_is_in_whole_seconds(garage: Garage) -> None:
    garage.command("Closing delay", 2.5).wait(100)
    assert garage.shown("Closing delay") == 2
    garage.opened().command("Door", 0).wait(1900)
    assert not garage.pressed
    garage.wait(200)
    assert garage.pressed == {BUTTON_PIN, CLOSE_PIN}


def test_the_closing_delay_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        Garage(firmware).command("Closing delay", 10).wait(SAVED_MS + 2000)
    with boot(library, tmp_path) as firmware:
        garage = Garage(firmware, door_open=True).command("Door", 0).wait(1000)
        assert garage.shown("Closing delay") == 10
        assert garage.beeping


@pytest.mark.parametrize(
    ("door_open", "position", "pins"),
    [(False, 1, {BUTTON_PIN, OPEN_PIN}), (True, 0, {BUTTON_PIN, CLOSE_PIN})],
    ids=["open", "close"],
)
def test_the_cover_presses_the_button_and_its_own_output(
    firmware: ctypes.CDLL, door_open: bool, position: int, pins: set[int]
) -> None:
    garage = Garage(firmware, door_open=door_open).command("Door", position).wait(100)
    assert garage.pressed == pins
    garage.wait(PRESS_MS)
    assert not garage.pressed


def test_the_cover_shows_the_limit_switches(garage: Garage) -> None:
    assert garage.shown("Door") == 0
    garage.opened()
    assert garage.shown("Door") == 1
    garage.closed()
    assert garage.shown("Door") == 0


def test_a_restart_presses_nothing(garage: Garage) -> None:
    garage.firmware.fw_shut_down()
    assert not garage.pressed
