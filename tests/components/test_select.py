"""Tests for the ratgdo log level select."""

from esphome.core import CORE
import pytest

from components.ratgdo.select import get_log_level_options


@pytest.mark.parametrize(
    ("sensor_types", "options"),
    [
        ((), ["Normal", "Verbose"]),
        (("openings",), ["Normal", "Verbose"]),
        (("distance",), ["Normal", "Verbose", "Verbose with distance"]),
    ],
)
def test_log_level_options(sensor_types: tuple[str, ...], options: list[str]) -> None:
    CORE.config = {"sensor": [{"platform": "ratgdo", "type": t} for t in sensor_types]}
    assert get_log_level_options() == options
