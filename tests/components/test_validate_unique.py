"""Tests for the validate_unique helpers in components/ratgdo/__init__.py.

The unique type checks must reject duplicates within a single validation
run but must not leak state across runs. Long lived processes such as the
dashboard editor validator (esphome vscode --ace) call CORE.reset() and
then revalidate, so state stored outside CORE.data would raise false
"Only one ... is allowed" errors on every validation after the first.
Regression test for https://github.com/ratgdo/esphome-ratgdo/issues/625.
"""

from collections.abc import Callable, Generator
from importlib import import_module
from pathlib import Path
import re
import sys

import pytest

# Add repo root to path so components.ratgdo is importable
sys.path.insert(0, str(Path(__file__).parent.parent.parent))

import esphome.config_validation as cv  # noqa: E402
from esphome.core import CORE  # noqa: E402
from esphome.types import ConfigType  # noqa: E402

from components.ratgdo import unique_type_validator, validate_unique  # noqa: E402


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None, None, None]:
    """Start and leave each test with clean per-run state."""
    CORE.reset()
    yield
    CORE.reset()


def test_duplicate_within_run_raises() -> None:
    validate_unique("sensor", "openings", "Only one openings sensor is allowed")
    with pytest.raises(cv.Invalid, match="Only one openings sensor is allowed"):
        validate_unique("sensor", "openings", "Only one openings sensor is allowed")


def test_state_does_not_leak_across_runs() -> None:
    validate_unique("sensor", "openings", "Only one openings sensor is allowed")
    CORE.reset()
    # A new validation run of the same config must pass
    validate_unique("sensor", "openings", "Only one openings sensor is allowed")


def test_kinds_are_isolated() -> None:
    # The same type name under different platforms must not collide
    validate_unique("sensor", "openings", "sensor dup")
    validate_unique("binary_sensor", "openings", "binary_sensor dup")


def test_different_values_within_run_pass() -> None:
    validate_unique("sensor", "openings", "dup")
    validate_unique("sensor", "paired_devices_total", "dup")


PLATFORM_TYPES = [
    (
        "binary_sensor",
        "openings",
        "Only one binary sensor of type 'openings' is allowed",
    ),
    ("number", "client_id", "Only one number of type 'client_id' is allowed"),
    ("sensor", "openings", "Only one sensor of type 'openings' is allowed"),
]


def _platform_validator(platform: str) -> Callable[[ConfigType], ConfigType]:
    """Return the unique type validator wired into a platform's CONFIG_SCHEMA."""
    schema = import_module(f"components.ratgdo.{platform}").CONFIG_SCHEMA
    (validator,) = (
        v
        for v in schema.validators
        if getattr(v, "__qualname__", "").startswith("unique_type_validator.")
    )
    return validator


@pytest.mark.parametrize(("platform", "entity_type", "message"), PLATFORM_TYPES)
def test_platform_duplicate_type_raises(
    platform: str, entity_type: str, message: str
) -> None:
    validator = _platform_validator(platform)
    config = {"type": entity_type}
    assert validator(config) is config
    with pytest.raises(cv.Invalid, match=f"^{re.escape(message)}$"):
        validator({"type": entity_type})


@pytest.mark.parametrize(("platform", "entity_type", "message"), PLATFORM_TYPES)
def test_platform_different_types_pass(
    platform: str, entity_type: str, message: str
) -> None:
    validator = _platform_validator(platform)
    validator({"type": entity_type})
    validator({"type": f"{entity_type}_other"})


def test_unique_type_validator_platforms_are_isolated() -> None:
    unique_type_validator("sensor", "sensor")({"type": "openings"})
    unique_type_validator("binary_sensor", "binary sensor")({"type": "openings"})
