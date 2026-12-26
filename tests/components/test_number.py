"""Tests for the numbers' generated config dump and their place among the components."""

from pathlib import Path

import pytest

from .conftest import DISTANCE_YAML, HUB_YAML, dump_call, generate_cpp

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
def test_the_hub_dumps_a_number(tmp_path: Path, number_type: str, label: str) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + NUMBERS_YAML)
    assert dump_call("log_number", label, f"my_{number_type}") in main


def test_the_numbers_stay_components_in_the_order_of_the_config(
    tmp_path: Path,
) -> None:
    """Each makes a preference in its setup(), and an ESP8266 finds the saved values by that order (#739)."""
    main = generate_cpp(tmp_path, HUB_YAML + NUMBERS_YAML)
    places = [main.index(f"App.register_component_(my_{type_}, ") for type_ in LABELS]
    assert places == sorted(places)
