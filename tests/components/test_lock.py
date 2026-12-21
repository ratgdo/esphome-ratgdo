"""Tests for the lock's generated publisher and config dump."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, defines, generate_cpp

LOCK_YAML = """
lock:
  - platform: ratgdo
    id: door_lock
    name: Lock
"""


def test_lock_calls(tmp_path: Path) -> None:
    """The hub's generated publisher and dump call publish_lock_state() and log_entity_header()."""
    main = generate_cpp(tmp_path, HUB_YAML + LOCK_YAML)
    assert "hub->set_lock_publisher(esphome__hub__lock_fn);" in main
    assert "ratgdo::publish_lock_state(::door_lock, esphome__arg_state);" in main
    assert (
        'log_entity_header(esphome__arg_log_tag, "  ", '
        'LOG_STR_LITERAL("RATGDO Lock"), ::door_lock);'
    ) in main


@pytest.mark.parametrize(
    ("yaml", "expected"),
    [
        pytest.param(HUB_YAML + LOCK_YAML, "1", id="lock"),
        pytest.param(HUB_YAML, "0", id="no_lock"),
    ],
)
def test_lock_state_observed(tmp_path: Path, yaml: str, expected: str) -> None:
    generate_cpp(tmp_path, yaml)
    assert defines()["RATGDO_LOCK_STATE_OBSERVED"] == expected
