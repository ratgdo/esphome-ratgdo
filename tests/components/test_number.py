"""Tests for the numbers' generated setup and config dump, both from the hub."""

from pathlib import Path

import pytest

from .conftest import DISTANCE_YAML, HUB_YAML, assert_hub_runs, generate_cpp

# Each type with its name in the dump, in the order of the config below
LABELS = {
    "rolling_code_counter": "Rolling Code Counter",
    "opening_duration": "Opening Duration",
    "closing_duration": "Closing Duration",
    "client_id": "Client ID",
    "target_distance_measurement": "Target Distance Measurement",
    "closing_delay": "Closing Delay",
}
NUMBERS_YAML = (
    DISTANCE_YAML
    + "number:\n"
    + "".join(
        f"  - {{platform: ratgdo, id: my_{type_}, type: {type_}, name: {type_}}}\n"
        for type_ in LABELS
    )
)


@pytest.mark.parametrize(("number_type", "label"), LABELS.items(), ids=LABELS)
def test_the_hub_loads_and_dumps_a_number(
    tmp_path: Path, number_type: str, label: str
) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + NUMBERS_YAML)
    assert_hub_runs(main, f"my_{number_type}", "log_number", label)
