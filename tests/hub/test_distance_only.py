"""A distance sensor and a target distance without a vehicle sensor, which alone uses the target."""

from __future__ import annotations

import ctypes

from .firmware import Board

YAML = """
ratgdo:
  id: hub
  protocol: secplusv2
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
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
"""


def test_the_target_can_be_set(firmware: ctypes.CDLL) -> None:
    assert Board(firmware).command("Target", 2000).shown("Target") == 2000


def test_the_distance_is_shown(firmware: ctypes.CDLL) -> None:
    firmware.vehicle_distance.argtypes = [ctypes.c_float]
    firmware.vehicle_distance(1.5)
    assert Board(firmware).wait(100).shown("Distance") == 1500
