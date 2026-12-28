"""Tests for the entities a hub has only one of: each type of a platform, the light and the lock."""

from collections.abc import Callable
from pathlib import Path

from esphome.core import CORE
import pytest

from .conftest import HUB_YAML, generate_cpp


@pytest.mark.parametrize(
    ("platform", "entity_type", "label"),
    [
        ("binary_sensor", "motion", "binary sensor"),
        ("number", "client_id", "number"),
        ("select", "log_level", "select"),
        ("select", "ttc_limit", "select"),
        ("sensor", "openings", "sensor"),
        ("text_sensor", "ttc_state", "text sensor"),
    ],
)
def test_a_second_one_of_a_type_is_refused(
    refused: Callable[[str], str], platform: str, entity_type: str, label: str
) -> None:
    output = refused(f"""{HUB_YAML}
{platform}:
  - {{platform: ratgdo, type: {entity_type}, name: First}}
  - {{platform: ratgdo, type: {entity_type}, name: Second}}
""")
    assert f"Only one {label} of type '{entity_type}' is allowed" in output


@pytest.mark.parametrize(
    ("platform", "first", "second"),
    [
        ("binary_sensor", "motion", "obstruction"),
        ("number", "client_id", "rolling_code_counter"),
        ("select", "log_level", "ttc_limit"),
        ("sensor", "openings", "paired_devices_total"),
        ("text_sensor", "ttc_state", "battery_state"),
    ],
)
def test_two_types_are_accepted(
    tmp_path: Path, platform: str, first: str, second: str
) -> None:
    generate_cpp(
        tmp_path,
        f"""{HUB_YAML}
{platform}:
  - {{platform: ratgdo, type: {first}, name: First}}
  - {{platform: ratgdo, type: {second}, name: Second}}
""",
    )


@pytest.mark.parametrize("platform", ["light", "lock"])
def test_a_second_light_or_lock_is_refused(
    refused: Callable[[str], str], platform: str
) -> None:
    output = refused(f"""{HUB_YAML}
{platform}:
  - {{platform: ratgdo, name: First}}
  - {{platform: ratgdo, name: Second}}
""")
    assert f"Only one RATGDO {platform} is allowed" in output


def test_a_config_can_be_validated_again(tmp_path: Path) -> None:
    """ESPHome's dashboard validates many times in one process; nothing of the first run may count
    as a second entity (https://github.com/ratgdo/esphome-ratgdo/issues/625)."""
    yaml = f"""{HUB_YAML}
light:
  - {{platform: ratgdo, name: Light}}
sensor:
  - {{platform: ratgdo, type: openings, name: Openings}}
"""
    generate_cpp(tmp_path, yaml)
    CORE.reset()
    generate_cpp(tmp_path, yaml)
