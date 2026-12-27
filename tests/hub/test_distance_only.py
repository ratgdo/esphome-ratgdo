"""A distance sensor and a target distance without a vehicle sensor, which alone uses the target, and one
duration number without the other."""

from __future__ import annotations

import ctypes

from .firmware import DISTANCE_YAML, HUB_YAML, Board

YAML = (
    HUB_YAML
    + DISTANCE_YAML
    + """
number:
  - platform: ratgdo
    type: target_distance_measurement
    name: Target
  - platform: ratgdo
    type: opening_duration
    name: Opening duration
"""
)


def test_the_target_can_be_set(firmware: ctypes.CDLL) -> None:
    assert Board(firmware).command("Target", 2000).shown("Target") == 2000


def test_the_distance_is_shown(firmware: ctypes.CDLL) -> None:
    assert Board(firmware).distance(1.5).wait(100).shown("Distance") == 1500


def test_one_duration_number_works_without_the_other(firmware: ctypes.CDLL) -> None:
    board = Board(firmware).command("Opening duration", 12.5).wait(100)
    assert board.shown("Opening duration") == 12.5
