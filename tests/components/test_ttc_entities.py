"""Tests for the schemas of the auto close entities."""

import pytest

from components.ratgdo.text_sensor import CONFIG_SCHEMA as TEXT_SENSOR_SCHEMA


def test_close_at_is_a_timestamp() -> None:
    """A timestamp text sensor that reads the system clock, with no time_id."""
    config = TEXT_SENSOR_SCHEMA(
        {"type": "ttc_close_at", "name": "Auto close at", "ratgdo_id": "hub"}
    )
    assert config["device_class"] == "timestamp"
    assert "time_id" not in config


@pytest.mark.parametrize("type_", ["ttc_state", "battery_state"])
def test_state_is_diagnostic(type_: str) -> None:
    config = TEXT_SENSOR_SCHEMA({"type": type_, "name": "State", "ratgdo_id": "hub"})
    assert config["entity_category"] == "diagnostic"
