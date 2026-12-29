"""Host tests for HubVehicle dynamic presence detection filtering."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
from pathlib import Path
import shutil

import pytest

from tests.door_control.door import real_headers
from tests.host_build import COMPONENT, build_library, copy_source, require_compiler

HERE = Path(__file__).resolve().parent
DOOR_STUBS = HERE.parent / "door_control" / "stubs"

# DoorState values (ratgdo_state.h)
DOOR_UNKNOWN, DOOR_OPEN, DOOR_CLOSED, DOOR_STOPPED, DOOR_OPENING, DOOR_CLOSING = (
    0,
    1,
    2,
    3,
    4,
    5,
)
# ObstructionState values (ratgdo_state.h)
OBST_OBSTRUCTED, OBST_CLEAR, OBST_UNKNOWN = 0, 1, 2

TARGET = 1000
IN_RANGE = 500
OUT_OF_RANGE = 2000


def _build(out: Path) -> Path:
    """Compile hub_vehicle.cpp and harness.cpp against the stub hub."""
    src = out / "src"
    for name in (
        "hub_vehicle.h",
        "hub_vehicle.cpp",
        "common.h",
        "observable.h",
        "ratgdo_state.h",
        "scheduler_ids.h",
        "macros.h",
    ):
        copy_source(COMPONENT / name, src / name)
    shutil.copyfile(HERE / "ratgdo.h", src / "ratgdo.h")
    (src / "esphome" / "core").mkdir(parents=True, exist_ok=True)
    (src / "esphome" / "core" / "defines.h").write_text(
        "#pragma once\n"
        "#define RATGDO_USE_VEHICLE_SENSORS\n"
        "#define RATGDO_VEHICLE_DETECTED_STATE_OBSERVED 0\n"
        "#define RATGDO_VEHICLE_ARRIVING_STATE_OBSERVED 0\n"
        "#define RATGDO_VEHICLE_LEAVING_STATE_OBSERVED 0\n"
    )
    return build_library(
        out / "vehicle_harness.so",
        [
            f"-I{src}",
            f"-I{DOOR_STUBS}",
            f"-I{real_headers(out)}",
            str(src / "hub_vehicle.cpp"),
            str(HERE / "harness.cpp"),
        ],
    )


@pytest.fixture(scope="module")
def vehicle_lib(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    require_compiler()
    lib = ctypes.CDLL(str(_build(tmp_path_factory.mktemp("vehicle"))))
    lib.vehicle_reset.restype = None
    lib.vehicle_set_target.argtypes = [ctypes.c_int16]
    lib.vehicle_set_target.restype = None
    lib.vehicle_distance.argtypes = [ctypes.c_int16]
    lib.vehicle_distance.restype = None
    lib.vehicle_door.argtypes = [ctypes.c_int]
    lib.vehicle_door.restype = None
    lib.vehicle_obstruction.argtypes = [ctypes.c_int]
    lib.vehicle_obstruction.restype = None
    lib.vehicle_advance.argtypes = [ctypes.c_uint32]
    lib.vehicle_advance.restype = None
    return lib


@pytest.fixture
def vehicle(vehicle_lib: ctypes.CDLL) -> Iterator[ctypes.CDLL]:
    vehicle_lib.vehicle_reset()
    vehicle_lib.vehicle_set_target(TARGET)
    yield vehicle_lib


def _feed(lib: ctypes.CDLL, distance: int, count: int) -> None:
    for _ in range(count):
        lib.vehicle_distance(distance)


def _feed_transitions(lib: ctypes.CDLL, transitions: int) -> None:
    """Fill the 256-sample window with a parked vehicle and an exact transition count."""
    # Start with enough in-range samples so the vehicle is detected and stays detected
    pattern = [IN_RANGE] * 256
    # Toggle alternating pairs near the start of the window to create `transitions` edges
    # Each isolated OUT_OF_RANGE sample surrounded by IN_RANGE adds 2 transitions.
    pairs = transitions // 2
    for idx in range(pairs):
        pattern[2 + idx * 2] = OUT_OF_RANGE
    if transitions % 2 == 1:
        pattern[0] = OUT_OF_RANGE
    for sample in pattern:
        lib.vehicle_distance(sample)


def test_boot_uses_default_threshold_and_no_obstruction_discount(
    vehicle: ctypes.CDLL,
) -> None:
    """At boot (t=0, before any door opening or obstruction), OFF requires 256 samples."""
    _feed(vehicle, IN_RANGE, 256)
    assert vehicle.vehicle_detected() == 1

    # 60 samples (smooth tier) or 20 samples (boot obstruction discount) must NOT clear
    _feed(vehicle, OUT_OF_RANGE, 255)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


def test_opening_before_full_history_keeps_default_threshold(
    vehicle: ctypes.CDLL,
) -> None:
    """Opening before 256 samples are collected does not treat empty bits as smooth."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 100)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_door(DOOR_OPENING)
    _feed(vehicle, OUT_OF_RANGE, 255)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


@pytest.mark.parametrize(
    ("transitions", "expected_samples"),
    [
        pytest.param(0, 60, id="smooth_0"),
        pytest.param(2, 60, id="smooth_2"),
        pytest.param(4, 256, id="default_4"),
        pytest.param(8, 256, id="default_8"),
        pytest.param(10, 768, id="jittery_10"),
        pytest.param(20, 768, id="jittery_20"),
    ],
)
def test_noise_tiers_select_departure_threshold(
    vehicle: ctypes.CDLL, transitions: int, expected_samples: int
) -> None:
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed_transitions(vehicle, transitions)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_door(DOOR_OPENING)
    _feed(vehicle, OUT_OF_RANGE, expected_samples - 1)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0
    assert vehicle.vehicle_leaving() == 1


def test_stopped_to_opening_measures_noise_floor(vehicle: ctypes.CDLL) -> None:
    """A STOPPED -> OPENING transition also updates the noise floor when history is full."""
    vehicle.vehicle_door(DOOR_STOPPED)
    _feed(vehicle, IN_RANGE, 256)
    assert vehicle.vehicle_detected() == 1

    vehicle.vehicle_door(DOOR_OPENING)
    _feed(vehicle, OUT_OF_RANGE, 59)
    assert vehicle.vehicle_detected() == 1
    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


def test_jittery_tier_clears_despite_sparse_stray_hits(vehicle: ctypes.CDLL) -> None:
    """Sparse stray in-range hits decay the counter instead of stalling departure forever."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed_transitions(vehicle, 12)
    vehicle.vehicle_door(DOOR_OPENING)

    # 1 stray in-range hit every 100 samples (1% noise): net +79 per 100 samples
    for _ in range(10):
        _feed(vehicle, OUT_OF_RANGE, 99)
        if vehicle.vehicle_detected() == 0:
            break
        vehicle.vehicle_distance(IN_RANGE)

    assert vehicle.vehicle_detected() == 0
    assert vehicle.vehicle_leaving() == 1


def test_weak_parked_car_above_on_threshold_does_not_clear(
    vehicle: ctypes.CDLL,
) -> None:
    """A parked car with 10% in-range readings (>= 5% ON threshold) stays detected."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 256)
    vehicle.vehicle_door(DOOR_OPENING)

    # 10% in-range: 9 misses (+9) then 1 hit (-20) => counter stays at 0
    for _ in range(100):
        _feed(vehicle, OUT_OF_RANGE, 9)
        vehicle.vehicle_distance(IN_RANGE)

    assert vehicle.vehicle_detected() == 1


def test_obstruction_discount_and_expiry(vehicle: ctypes.CDLL) -> None:
    """Obstruction cuts required samples to max(15, required / 3) for 15 s only."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 256)
    vehicle.vehicle_door(DOOR_OPENING)

    # Smooth tier (60) with obstruction -> 20 samples
    vehicle.vehicle_obstruction(OBST_OBSTRUCTED)
    vehicle.vehicle_obstruction(OBST_CLEAR)
    _feed(vehicle, OUT_OF_RANGE, 19)
    assert vehicle.vehicle_detected() == 1
    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0

    # Wait out both the 3 s off-hold and the 15 s obstruction window, then re-detect and re-measure
    vehicle.vehicle_advance(15000)
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 256)
    assert vehicle.vehicle_detected() == 1
    vehicle.vehicle_door(DOOR_OPENING)

    # Obstruction discount expired -> back to full 60 samples
    _feed(vehicle, OUT_OF_RANGE, 59)
    assert vehicle.vehicle_detected() == 1
    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


def test_obstruction_timeout_expires_while_vehicle_stays_detected(
    vehicle: ctypes.CDLL,
) -> None:
    """The 15 s obstruction timeout restores the full threshold without re-detecting."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 256)
    vehicle.vehicle_door(DOOR_OPENING)

    vehicle.vehicle_obstruction(OBST_OBSTRUCTED)
    vehicle.vehicle_obstruction(OBST_CLEAR)
    vehicle.vehicle_advance(15000)

    # Discount expired while still detected -> requires full 60 samples, not 20
    _feed(vehicle, OUT_OF_RANGE, 59)
    assert vehicle.vehicle_detected() == 1
    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


def test_arrival_does_not_inherit_empty_garage_noise_or_arrival_obstruction(
    vehicle: ctypes.CDLL,
) -> None:
    """Opening an empty garage and breaking the beam on arrival keeps the 256-sample default tier."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, OUT_OF_RANGE, 256)
    assert vehicle.vehicle_detected() == 0

    vehicle.vehicle_door(DOOR_OPENING)
    vehicle.vehicle_obstruction(OBST_OBSTRUCTED)
    _feed(vehicle, IN_RANGE, 20)
    vehicle.vehicle_obstruction(OBST_CLEAR)
    assert vehicle.vehicle_detected() == 1
    assert vehicle.vehicle_arriving() == 1

    # Neither 20 samples (obstruction discount) nor 60 samples (empty-floor smooth tier) may clear
    _feed(vehicle, OUT_OF_RANGE, 255)
    assert vehicle.vehicle_detected() == 1
    assert vehicle.vehicle_leaving() == 0

    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0


def test_off_hold_prevents_immediate_bounce_back_to_detected(
    vehicle: ctypes.CDLL,
) -> None:
    """After clearing to NO, brief in-range samples during the 3 s hold do not bounce to YES."""
    vehicle.vehicle_door(DOOR_CLOSED)
    _feed(vehicle, IN_RANGE, 256)
    vehicle.vehicle_door(DOOR_OPENING)
    _feed(vehicle, OUT_OF_RANGE, 60)
    assert vehicle.vehicle_detected() == 0

    # 20 in-range samples (7% >= 5% ON threshold) during the 3 s hold must NOT flip back
    _feed(vehicle, IN_RANGE, 20)
    assert vehicle.vehicle_detected() == 0

    # After the 3 s hold expires, an out-of-range reading must NOT trigger a false arrival
    vehicle.vehicle_advance(3000)
    vehicle.vehicle_distance(OUT_OF_RANGE)
    assert vehicle.vehicle_detected() == 0
    assert vehicle.vehicle_arriving() == 0

    # A fresh in-range reading after the hold detects the returning car
    vehicle.vehicle_distance(IN_RANGE)
    assert vehicle.vehicle_detected() == 1
    assert vehicle.vehicle_arriving() == 1
