"""Tests for the lock's generated publisher and config dump."""

from pathlib import Path

from .conftest import HUB_YAML, defines, generate_cpp

LOCK_YAML = """
lock:
  - platform: ratgdo
    id: door_lock
    name: Lock
"""

PUBLISH = (
    "if (esphome__arg_state != ratgdo::LockState::UNKNOWN) "
    "::door_lock->publish_state(esphome__arg_state == ratgdo::LockState::LOCKED "
    "? lock::LOCK_STATE_LOCKED : lock::LOCK_STATE_UNLOCKED);"
)


def _generate(tmp_path: Path) -> str:
    return generate_cpp(tmp_path, HUB_YAML + LOCK_YAML)


def test_publisher_maps_locked_and_unlocked(tmp_path: Path) -> None:
    """LOCKED and UNLOCKED publish the matching lock state; UNKNOWN publishes nothing."""
    main = _generate(tmp_path)
    assert "hub->set_lock_publisher(esphome__hub__lock_fn);" in main
    assert PUBLISH in main


def test_dump_logs_the_lock(tmp_path: Path) -> None:
    main = _generate(tmp_path)
    assert (
        "{ const char *const TAG = esphome__arg_log_tag; "
        'LOG_LOCK("  ", "RATGDO Lock", ::door_lock); }'
    ) in main


def test_no_lock_class_hooks(tmp_path: Path) -> None:
    """The lock class keeps only control(); the hub reaches nothing else on it."""
    main = _generate(tmp_path)
    assert "on_lock_state(" not in main
    assert "dump_child_config(" not in main


def test_lock_observes_lock_state(tmp_path: Path) -> None:
    _generate(tmp_path)
    assert defines()["RATGDO_LOCK_STATE_OBSERVED"] == "1"


def test_no_lock_no_lock_state(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML)
    assert defines()["RATGDO_LOCK_STATE_OBSERVED"] == "0"
