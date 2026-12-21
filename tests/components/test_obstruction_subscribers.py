"""Tests for how many subscribers the obstruction state is sized for in generated code."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, defines, generate_cpp

# Dry contact needs its limit switches, as base_drycontact.yaml wires them
DRY_CONTACT_HUB = """\
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
"""
LIMIT_SWITCHES = """\
  - platform: gpio
    id: open_limit
    pin: GPIO18
  - platform: gpio
    id: close_limit
    pin: GPIO19
"""
OBSTRUCTION_SENSOR = """\
  - platform: ratgdo
    id: obstruction
    name: Obstruction
    type: obstruction
"""


@pytest.mark.parametrize(
    ("protocol", "hub", "binary_sensors", "subscribers"),
    [
        pytest.param("secplusv1", "", "", "0", id="secplusv1"),
        pytest.param(
            "secplusv1",
            "",
            "binary_sensor:\n" + OBSTRUCTION_SENSOR,
            "1",
            id="secplusv1_sensor",
        ),
        pytest.param("secplusv2", "", "", "0", id="secplusv2"),
        pytest.param(
            "secplusv2",
            "",
            "binary_sensor:\n" + OBSTRUCTION_SENSOR,
            "1",
            id="secplusv2_sensor",
        ),
        pytest.param(
            "drycontact",
            DRY_CONTACT_HUB,
            "binary_sensor:\n" + LIMIT_SWITCHES,
            "1",
            id="drycontact",
        ),
        pytest.param(
            "drycontact",
            DRY_CONTACT_HUB,
            "binary_sensor:\n" + LIMIT_SWITCHES + OBSTRUCTION_SENSOR,
            "2",
            id="drycontact_sensor",
        ),
    ],
)
def test_obstruction_state_slots(
    tmp_path: Path, protocol: str, hub: str, binary_sensors: str, subscribers: str
) -> None:
    """The obstruction binary sensor's hub function takes one slot, and on dry contact the door
    code's own subscription (DryContact::setup()) takes another, so neither is dropped."""
    yaml = HUB_YAML.replace("  id: hub\n", f"  id: hub\n  protocol: {protocol}\n{hub}")
    generate_cpp(tmp_path, yaml + binary_sensors)
    assert defines()["RATGDO_MAX_OBSTRUCTION_STATE_SUBSCRIBERS"] == subscribers
