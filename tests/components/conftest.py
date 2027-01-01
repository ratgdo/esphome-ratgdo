"""Fixtures for component tests, mirroring ESPHome's own test conftest."""

from collections.abc import Callable, Generator
import contextvars
from pathlib import Path
import re

from esphome import config, final_validate
from esphome.__main__ import generate_cpp_contents
from esphome.config import Config, read_config
from esphome.const import (
    KEY_CORE,
    KEY_TARGET_FRAMEWORK,
    KEY_TARGET_PLATFORM,
    PlatformFramework,
)
from esphome.core import CORE, ID
from esphome.types import ConfigType
import pytest

COMPONENTS = Path(__file__).parents[2] / "components"

# An ESP32 config with the ratgdo hub (id hub) loaded from this checkout; tests append their
# entities to it
HUB_YAML = f"""
esphome:
  name: test
esp32:
  board: esp32dev
  framework:
    type: esp-idf
external_components:
  - source:
      type: local
      path: {COMPONENTS}
logger:
ratgdo:
  id: hub
  output_gdo_pin: GPIO17
  input_gdo_pin: GPIO21
  input_obst_pin:
    number: GPIO4
    inverted: true
    mode: INPUT_PULLUP
"""

# The same for an ESP8266, whose Security+ needs UART_YAML
ESP8266_YAML = f"""
esphome:
  name: test
esp8266:
  board: d1_mini
external_components:
  - source:
      type: local
      path: {COMPONENTS}
logger:
ratgdo:
  output_gdo_pin: D1
  input_gdo_pin: D2
  input_obst_pin: D7
"""

# The uart: block of an ESP8266 board, on the hub's own pins; tests append the baud rate
UART_YAML = """
uart:
  tx_pin:
    number: D1
    inverted: true
    allow_other_uses: true
  rx_pin:
    number: D2
    inverted: true
    mode: INPUT_PULLUP
    allow_other_uses: true
"""

# A whole ESP8266 config of each Security+ version
ESP8266_SECPLUS1 = (
    ESP8266_YAML
    + "  protocol: secplusv1\n"
    + UART_YAML
    + "  baud_rate: 1200\n  parity: EVEN\n"
)
ESP8266_SECPLUS2 = (
    ESP8266_YAML
    + "  protocol: secplusv2\n"
    + UART_YAML
    + "  baud_rate: 9600\n  auto_baud_sync_byte: 0x55\n"
)

# After HUB_YAML: dry contact with its two limit switches
LIMIT_SWITCHES = """\
  protocol: drycontact
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
binary_sensor:
  - platform: template
    id: open_limit
  - platform: template
    id: close_limit
"""

# The distance sensor, which the vehicle sensors need
DISTANCE_YAML = """
i2c:
  sda: GPIO18
  scl: GPIO19
sensor:
  - platform: vl53l4cx
    id: tof
  - platform: ratgdo
    type: distance
    distance_sensor_id: tof
    name: Distance
"""

# Added to the hub: a door encoder
ENCODER_YAML = """  encoder_sensor: encoder
  encoder_pin_a: GPIO22
  encoder_pin_b: GPIO23
sensor:
  - platform: ratgdo
    type: encoder
    id: encoder
    name: Encoder
"""


def generate_cpp(tmp_path: Path, yaml: str) -> str:
    """Validate ``yaml`` and run the real codegen; return the global and main sections."""
    path = tmp_path / "test.yaml"
    path.write_text(yaml)
    CORE.config_path = path
    CORE.config = read_config({})
    assert CORE.config is not None, "the test config failed validation"
    generate_cpp_contents(CORE.config)
    return CORE.cpp_global_section + CORE.cpp_main_section


def dump_call(log_fn: str, label: str, var: str) -> str:
    """The generated line with which the hub's dump_config() prints an entity."""
    return (
        f'{log_fn}(esphome__arg_log_tag, "  ", '
        f'LOG_STR_LITERAL("RATGDO {label}"), ::{var});'
    )


def _function_body(main: str, name: str) -> str:
    match = re.search(
        rf"^void ratgdo::{name}\([^)\n]*\) \{{\n(.*?)^\}}",
        main,
        re.DOTALL | re.MULTILINE,
    )
    assert match is not None, f"no {name}()"
    return match.group(1)


def publisher_body(main: str, name: str) -> str:
    """What the generated publish_<name>() does."""
    return _function_body(main, f"publish_{name}")


def setup_body(main: str) -> str:
    """What the hub's setup() does for its entities."""
    return _function_body(main, "setup_entities")


def assert_hub_runs(main: str, var: str, log_fn: str, label: str) -> None:
    """The hub calls the entity's setup() and prints its config: it is no component."""
    assert_hub_calls(main, f"::{var}->setup();", var, log_fn, label)


def assert_hub_calls(main: str, call: str, var: str, log_fn: str, label: str) -> None:
    """As assert_hub_runs(), with what the hub's setup() calls."""
    assert call in setup_body(main)
    assert dump_call(log_fn, label, var) in main
    assert f"App.register_component_({var}" not in main


def defines() -> dict[str, str | None]:
    """Each define's value as written in defines.h (None for a bare define)."""
    return {
        define.name: None if define.value is None else str(define.value)
        for define in CORE.defines
    }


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
def refused(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> Callable[[str], str]:
    """Fixture to check that a YAML fails validation; it returns what ESPHome prints."""

    def check(yaml: str) -> str:
        with pytest.raises(AssertionError, match="failed validation"):
            generate_cpp(tmp_path, yaml)
        return capsys.readouterr().out

    return check


@pytest.fixture
def set_hub() -> Callable[[ConfigType], None]:
    """Fixture to put a ratgdo hub, with its id declared, in the per-test full config."""

    def setter(hub: ConfigType) -> None:
        full = final_validate.full_config.get()
        full["ratgdo"] = [hub]
        full.declare_ids.append(
            (ID(hub["id"], is_declaration=True), ["ratgdo", 0, "id"])
        )

    return setter
