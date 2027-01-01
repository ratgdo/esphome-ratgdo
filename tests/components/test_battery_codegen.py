"""Tests for the generated code of the battery state text sensor."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, defines, generate_cpp, publisher_body

BATTERY_YAML = """
text_sensor:
  - platform: ratgdo
    id: battery
    type: battery_state
    name: Opener battery
"""


def test_battery_calls(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + BATTERY_YAML)
    body = publisher_body(main, "battery_state")
    assert "ratgdo::BatteryStateLabels" in body
    assert "ratgdo::state_bytes(" in body
    assert (
        "ratgdo::publish_state_unknown<ratgdo::BatteryStateLabels>(::battery);" in main
    )


@pytest.mark.parametrize(
    ("yaml", "observed"),
    [
        pytest.param(HUB_YAML, "0", id="none"),
        pytest.param(HUB_YAML + BATTERY_YAML, "1", id="battery"),
    ],
)
def test_battery_observed(tmp_path: Path, yaml: str, observed: str) -> None:
    generate_cpp(tmp_path, yaml)
    assert defines()["RATGDO_BATTERY_STATE_OBSERVED"] == observed
