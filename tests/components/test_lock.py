"""Tests for the lock's generated publisher and config dump."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, dump_call, generate_cpp, observed

LOCK_YAML = """
lock:
  - platform: ratgdo
    id: door_lock
    name: Lock
"""


def test_lock_calls(tmp_path: Path) -> None:
    """The hub's generated publisher and dump call publish_lock_state() and log_entity_header()."""
    main = generate_cpp(tmp_path, HUB_YAML + LOCK_YAML)
    assert "hub->set_lock_state_publisher(esphome__hub__lock_state_fn);" in main
    assert "ratgdo::publish_lock_state(::door_lock, esphome__arg_state);" in main
    assert dump_call("log_entity_header", "Lock", "door_lock") in main


@pytest.mark.parametrize(
    ("yaml", "expected"),
    [
        pytest.param(HUB_YAML + LOCK_YAML, True, id="lock"),
        pytest.param(HUB_YAML, False, id="no_lock"),
    ],
)
def test_lock_state_observed(tmp_path: Path, yaml: str, expected: bool) -> None:
    generate_cpp(tmp_path, yaml)
    assert ("LOCK_STATE" in observed()) == expected
