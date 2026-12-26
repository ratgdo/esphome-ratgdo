"""Config validation of the entities that work from the distance sensor."""

from pathlib import Path

from esphome.config import read_config
from esphome.core import CORE
import pytest

from .conftest import DISTANCE_YAML, HUB_YAML

ENTITY = """
{}:
  - platform: ratgdo
    name: Entity
    type: {}
"""


ENTITIES = pytest.mark.parametrize(
    ("domain", "entity_type"),
    [
        ("binary_sensor", "vehicle_detected"),
        ("binary_sensor", "vehicle_arriving"),
        ("binary_sensor", "vehicle_leaving"),
        ("number", "target_distance_measurement"),
    ],
)


def _accepted(tmp_path: Path, yaml: str) -> bool:
    CORE.config_path = tmp_path / "test.yaml"
    CORE.config_path.write_text(HUB_YAML + yaml)
    return read_config({}) is not None


@ENTITIES
def test_an_entity_with_the_distance_sensor_is_accepted(
    tmp_path: Path, domain: str, entity_type: str
) -> None:
    assert _accepted(tmp_path, ENTITY.format(domain, entity_type) + DISTANCE_YAML)


@ENTITIES
def test_an_entity_needs_the_distance_sensor(
    tmp_path: Path, domain: str, entity_type: str, capsys: pytest.CaptureFixture[str]
) -> None:
    assert not _accepted(tmp_path, ENTITY.format(domain, entity_type))
    assert "requires a ratgdo sensor of type distance" in capsys.readouterr().out
