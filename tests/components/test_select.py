"""Tests for the ratgdo select platform (log_level)."""

from collections.abc import Generator
from pathlib import Path
import sys

import pytest

# Add repo root to path so components.ratgdo is importable
sys.path.insert(0, str(Path(__file__).parent.parent.parent))

import esphome.config_validation as cv  # noqa: E402
from esphome.const import CONF_PLATFORM, CONF_SENSOR  # noqa: E402
from esphome.core import CORE  # noqa: E402

from components.ratgdo.select import (  # noqa: E402
    CONF_TYPE,
    LOG_LEVEL_OPTIONS_BASE,
    LOG_LEVEL_OPTIONS_DISTANCE,
    get_log_level_options,
    validate_unique_type,
)


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None, None, None]:
    """Start and leave each test with clean per-run state."""
    CORE.reset()
    yield
    CORE.reset()


def test_log_level_options_without_distance_sensor() -> None:
    CORE.config = {
        CONF_SENSOR: [
            {CONF_PLATFORM: "ratgdo", CONF_TYPE: "openings"},
            {CONF_PLATFORM: "wifi_signal"},
        ]
    }
    assert get_log_level_options() == LOG_LEVEL_OPTIONS_BASE


def test_log_level_options_with_no_sensors() -> None:
    CORE.config = {}
    assert get_log_level_options() == LOG_LEVEL_OPTIONS_BASE


def test_log_level_options_with_distance_sensor() -> None:
    CORE.config = {
        CONF_SENSOR: [
            {CONF_PLATFORM: "wifi_signal"},
            {CONF_PLATFORM: "ratgdo", CONF_TYPE: "distance"},
        ]
    }
    assert get_log_level_options() == LOG_LEVEL_OPTIONS_DISTANCE


def test_duplicate_log_level_select_raises() -> None:
    validate_unique_type({CONF_TYPE: "log_level"})
    with pytest.raises(
        cv.Invalid, match="Only one select of type 'log_level' is allowed"
    ):
        validate_unique_type({CONF_TYPE: "log_level"})


def test_log_level_select_resets_across_runs() -> None:
    validate_unique_type({CONF_TYPE: "log_level"})
    CORE.reset()
    validate_unique_type({CONF_TYPE: "log_level"})
