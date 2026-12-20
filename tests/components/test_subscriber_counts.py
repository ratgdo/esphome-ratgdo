"""Tests for the observable subscriber counts the shared generated functions need."""

from collections.abc import Callable

from esphome.core import CORE
import pytest

from components.ratgdo import (
    _get_data,
    has_vehicle_sensors,
    subscribe_door_action_delayed,
    subscribe_vehicle_arriving,
)


@pytest.mark.parametrize(
    ("subscribe", "field"),
    [
        pytest.param(
            subscribe_vehicle_arriving, "vehicle_arriving", id="vehicle_arriving"
        ),
        pytest.param(
            subscribe_door_action_delayed,
            "door_action_delayed",
            id="door_action_delayed",
        ),
    ],
)
def test_shared_publisher_takes_one_slot(
    subscribe: Callable[[], None], field: str
) -> None:
    """Every entity adds to one generated function, so the observable needs one slot."""
    for _ in range(3):
        subscribe()
    assert getattr(_get_data(), field) == 1


@pytest.mark.parametrize(
    ("binary_sensors", "expected"),
    [
        pytest.param(
            [{"platform": "ratgdo", "type": "vehicle_detected"}], True, id="vehicle"
        ),
        pytest.param([{"platform": "ratgdo", "type": "motion"}], False, id="motion"),
        pytest.param(
            [{"platform": "gpio", "type": "vehicle_detected"}], False, id="other"
        ),
        pytest.param([], False, id="none"),
    ],
)
def test_has_vehicle_sensors(binary_sensors: list[dict], expected: bool) -> None:
    """The LED switch and beeper feed on vehicle_arriving only when it is compiled in."""
    CORE.config = {"binary_sensor": binary_sensors}
    assert has_vehicle_sensors() is expected
