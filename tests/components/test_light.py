"""Tests for the light's generated publisher and config dump."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, defines, generate_cpp

LIGHT_YAML = """
light:
  - platform: ratgdo
    id: garage_light
    name: Light
"""


@pytest.mark.parametrize(
    "call",
    [
        pytest.param("hub->set_light_publisher(esphome__hub__light_fn);", id="hooked"),
        pytest.param(
            "ratgdo::publish_light_state(::ratgdo_ratgdolightoutput_id, esphome__arg_state);",
            id="publishes",
        ),
        pytest.param(
            'log_entity_header(esphome__arg_log_tag, "  ", LOG_STR_LITERAL("RATGDO Light"), ::garage_light);',
            id="dumps",
        ),
    ],
)
def test_light_generates_call(tmp_path: Path, call: str) -> None:
    assert call in generate_cpp(tmp_path, HUB_YAML + LIGHT_YAML)


@pytest.mark.parametrize(
    ("yaml", "observed"),
    [
        pytest.param(HUB_YAML + LIGHT_YAML, "1", id="light"),
        pytest.param(HUB_YAML, "0", id="no_light"),
    ],
)
def test_light_state_observed(tmp_path: Path, yaml: str, observed: str) -> None:
    generate_cpp(tmp_path, yaml)
    assert defines()["RATGDO_LIGHT_STATE_OBSERVED"] == observed
