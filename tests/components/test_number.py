"""Tests for the numbers' generated config dump and their place among the components."""

from pathlib import Path

import pytest

from .conftest import DISTANCE_YAML, HUB_YAML, generate_cpp

NUMBERS_YAML = (
    DISTANCE_YAML
    + """
number:
  - {platform: ratgdo, id: rolling_code, type: rolling_code_counter, name: Rolling code}
  - {platform: ratgdo, id: opening, type: opening_duration, name: Opening}
  - {platform: ratgdo, id: closing, type: closing_duration, name: Closing}
  - {platform: ratgdo, id: client, type: client_id, name: Client}
  - {platform: ratgdo, id: target, type: target_distance_measurement, name: Target}
  - {platform: ratgdo, id: delay_time, type: closing_delay, name: Delay}
"""
)


@pytest.mark.parametrize(
    ("number", "label"),
    [
        ("rolling_code", "Rolling Code Counter"),
        ("opening", "Opening Duration"),
        ("closing", "Closing Duration"),
        ("client", "Client Id"),
        ("target", "Target Distance Measurement"),
        ("delay_time", "Closing Delay"),
    ],
)
def test_the_hub_dumps_a_number(tmp_path: Path, number: str, label: str) -> None:
    assert (
        'log_number(esphome__arg_log_tag, "  ", '
        f'LOG_STR_LITERAL("RATGDO {label}"), ::{number});'
    ) in generate_cpp(tmp_path, HUB_YAML + NUMBERS_YAML)


def test_the_numbers_stay_components_in_the_order_of_the_config(
    tmp_path: Path,
) -> None:
    """Each makes a preference in its setup(), and an ESP8266 finds the saved values by that order (#739)."""
    main = generate_cpp(tmp_path, HUB_YAML + NUMBERS_YAML)
    numbers = ("rolling_code", "opening", "closing", "client", "target", "delay_time")
    places = [main.index(f"App.register_component_({number}") for number in numbers]
    assert places == sorted(places)
