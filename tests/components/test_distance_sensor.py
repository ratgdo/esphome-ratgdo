"""Tests for the distance sensor in generated code."""

from pathlib import Path

from .conftest import DISTANCE_YAML, HUB_YAML, assert_hub_runs, generate_cpp


def test_the_hub_sets_up_and_dumps_the_distance_sensor(tmp_path: Path) -> None:
    yaml = HUB_YAML + DISTANCE_YAML + "    id: my_distance\n"
    main = generate_cpp(tmp_path, yaml)
    assert_hub_runs(main, "my_distance", "log_sensor", "Distance")
