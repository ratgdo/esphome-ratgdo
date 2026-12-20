"""Fixtures for component tests, mirroring ESPHome's own test conftest."""

from collections.abc import Callable, Generator
import contextvars
from typing import Any

from esphome import config, final_validate
from esphome.config import Config
from esphome.const import (
    KEY_CORE,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
    PlatformFramework,
)
from esphome.core import CORE
from esphome.types import ConfigType
import pytest


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None]:
    """Reset CORE before and after each test.

    Unlike ESPHome's upstream fixture, it also resets before the test, so the
    first component test does not see state left by collection or other tests.
    """
    CORE.reset()
    CORE.testing_mode = False
    yield
    CORE.reset()
    CORE.testing_mode = False  # reset() leaves it, so a test enabling it would leak


@pytest.fixture(autouse=True)
def reset_full_config() -> Generator[None]:
    """Give each test a clean final-validate config and restore it after."""
    token = final_validate.full_config.set(Config())
    yield
    final_validate.full_config.reset(token)


@pytest.fixture
def set_core_config() -> Generator[Callable[..., None]]:
    """Fixture to set up the core configuration for tests.

    Call it as ``set_core_config(PlatformFramework.ESP32_IDF, platform_data=...)``.
    Unlike ESPHome's upstream fixture, it restores path_context after the test.
    """
    tokens: list[contextvars.Token[list[str]]] = []

    def setter(
        platform_framework: PlatformFramework,
        /,
        *,
        core_data: ConfigType | None = None,
        platform_data: ConfigType | None = None,
        full_config: dict[str, ConfigType] | Config | None = None,
    ) -> None:
        platform, framework = platform_framework.value

        # Set base core configuration
        CORE.data[KEY_CORE] = {
            KEY_TARGET_PLATFORM: platform.value,
            KEY_TARGET_FRAMEWORK: framework.value,
        }

        # Update with any additional core data
        if core_data:
            CORE.data[KEY_CORE].update(core_data)

        # Set platform-specific data
        if platform_data:
            CORE.data[platform.value] = platform_data

        tokens.append(config.path_context.set([]))
        # Production always installs a Config (a FinalValidateConfig), never a plain dict.
        if not isinstance(full_config, Config):
            full = Config()
            full.update(full_config or {})
            full_config = full
        final_validate.full_config.set(full_config)

    yield setter
    for token in reversed(tokens):
        config.path_context.reset(token)


@pytest.fixture
def set_component_config() -> Callable[[str, Any], None]:
    """Fixture to set a component configuration in the mock config.

    Writes into the per-test full config from reset_full_config, or the one
    set_core_config installed.
    """

    def setter(name: str, value: Any) -> None:
        final_validate.full_config.get()[name] = value

    return setter
