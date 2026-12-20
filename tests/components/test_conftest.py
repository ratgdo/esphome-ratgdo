"""Tests for the shared component test fixtures."""

from collections.abc import Callable, Generator
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent.parent))

from esphome import config  # noqa: E402
from esphome.const import PlatformFramework  # noqa: E402


@pytest.fixture
def outer_path() -> Generator[None]:
    """Set a path before set_core_config and check it is back after its teardown."""
    token = config.path_context.set(["outer"])
    yield
    assert config.path_context.get() == ["outer"]
    config.path_context.reset(token)


def test_set_core_config_restores_path_context(
    outer_path: None, set_core_config: Callable[..., None]
) -> None:
    set_core_config(PlatformFramework.ESP32_IDF)
    set_core_config(PlatformFramework.ESP8266_ARDUINO)
    assert config.path_context.get() == []
