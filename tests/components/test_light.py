"""Tests for the light's generated publisher and config dump."""

from pathlib import Path

import pytest

from .conftest import ESP8266_SECPLUS2, HUB_YAML, dump_call, generate_cpp, observed

LIGHT_YAML = """
light:
  - platform: ratgdo
    id: garage_light
    name: Light
"""


@pytest.mark.parametrize(
    "call",
    [
        pytest.param(
            "hub->set_light_state_publisher(esphome__hub__light_state_fn);", id="hooked"
        ),
        pytest.param(
            "ratgdo::publish_light_state(::ratgdo_ratgdolightoutput_id, ::garage_light, esphome__arg_state);",
            id="publishes",
        ),
        pytest.param(
            dump_call("log_entity_header", "Light", "garage_light"), id="dumps"
        ),
    ],
)
def test_light_generates_call(tmp_path: Path, call: str) -> None:
    assert call in generate_cpp(tmp_path, HUB_YAML + LIGHT_YAML)


@pytest.mark.parametrize(
    ("yaml", "expected"),
    [
        pytest.param(HUB_YAML + LIGHT_YAML, True, id="light"),
        pytest.param(HUB_YAML, False, id="no_light"),
    ],
)
def test_light_state_observed(tmp_path: Path, yaml: str, expected: bool) -> None:
    generate_cpp(tmp_path, yaml)
    assert ("LIGHT_STATE" in observed()) == expected


def test_dump_indent_stays_in_flash_on_esp8266(tmp_path: Path) -> None:
    """A plain string literal would take RAM there."""
    cpp = generate_cpp(tmp_path, ESP8266_SECPLUS2 + LIGHT_YAML)
    assert 'PROGMEM = "  ";' in cpp
