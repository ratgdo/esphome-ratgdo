"""Tests for the ratgdo log level select."""

from collections.abc import Generator
from pathlib import Path
import sys

import pytest

# Add repo root to path so components.ratgdo is importable
sys.path.insert(0, str(Path(__file__).parent.parent.parent))

import esphome.config_validation as cv  # noqa: E402
from esphome.core import CORE  # noqa: E402

from components.ratgdo.select import get_log_level_options, validate_unique_select  # noqa: E402
from components.ratgdo.sensor import _mark_distance  # noqa: E402


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None, None, None]:
    """Start and leave each test with clean per-run state."""
    CORE.reset()
    yield
    CORE.reset()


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
