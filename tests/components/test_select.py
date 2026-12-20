"""Tests for the ratgdo log level select."""

import esphome.config_validation as cv
import pytest

from components.ratgdo.select import get_log_level_options, validate_unique_select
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


def test_duplicate_log_level_select_raises() -> None:
    validate_unique_select({})
    with pytest.raises(cv.Invalid, match="Only one ratgdo log level select"):
        validate_unique_select({})


def test_duplicate_ttc_limit_select_raises() -> None:
    validate_unique_select({"type": "ttc_limit"})
    with pytest.raises(cv.Invalid, match="Only one ratgdo auto close time select"):
        validate_unique_select({"type": "ttc_limit"})


def test_log_level_and_ttc_limit_selects_together() -> None:
    validate_unique_select({"type": "log_level"})
    validate_unique_select({"type": "ttc_limit"})
