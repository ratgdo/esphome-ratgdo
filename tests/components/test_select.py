"""Tests for the ratgdo log level select."""

import pytest

from components.ratgdo.select import get_log_level_options
from components.ratgdo.sensor import _mark_distance


@pytest.mark.parametrize(
    ("sensor_types", "options"),
    [
        ((), ["Normal", "Verbose"]),
        (("openings",), ["Normal", "Verbose"]),
        (("distance",), ["Normal", "Verbose", "Verbose with distance"]),
    ],
)
def test_log_level_options(sensor_types: tuple[str, ...], options: list[str]) -> None:
    for sensor_type in sensor_types:
        _mark_distance({"type": sensor_type})
    assert get_log_level_options() == options
