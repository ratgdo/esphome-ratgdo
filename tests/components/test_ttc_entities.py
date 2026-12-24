"""Tests for the validation of the Security+ 2.0 only entities: auto close, the battery,
the light button and a refused close."""

from collections.abc import Callable

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.binary_sensor import final_validate as binary_sensor_validate
from components.ratgdo.select import final_validate as select_validate
from components.ratgdo.sensor import final_validate as sensor_validate
from components.ratgdo.switch import final_validate as switch_validate
from components.ratgdo.text_sensor import (
    CONFIG_SCHEMA as TEXT_SENSOR_SCHEMA,
    final_validate as text_sensor_validate,
)

ENTITIES = [
    pytest.param(
        binary_sensor_validate,
        {"type": "close_refused", "ratgdo_id": "hub"},
        id="close_refused",
    ),
    pytest.param(
        binary_sensor_validate,
        {"type": "light_button", "ratgdo_id": "hub"},
        id="light_button",
    ),
    pytest.param(
        switch_validate,
        {"type": "hold_auto_close", "ratgdo_id": "hub"},
        id="hold_auto_close",
    ),
    pytest.param(
        text_sensor_validate, {"type": "ttc_state", "ratgdo_id": "hub"}, id="ttc_state"
    ),
    pytest.param(
        text_sensor_validate,
        {"type": "battery_state", "ratgdo_id": "hub"},
        id="battery_state",
    ),
    pytest.param(
        sensor_validate, {"type": "ttc_limit", "ratgdo_id": "hub"}, id="ttc_limit"
    ),
    pytest.param(
        text_sensor_validate,
        {"type": "ttc_close_at", "ratgdo_id": "hub"},
        id="ttc_close_at",
    ),
    pytest.param(
        select_validate,
        {"type": "ttc_limit", "ratgdo_id": "hub"},
        id="ttc_limit_select",
    ),
]


@pytest.mark.parametrize(("validate", "entity"), ENTITIES)
def test_accepted_with_secplusv2(
    validate: Callable[[ConfigType], None],
    entity: ConfigType,
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "protocol": "secplusv2"})
    validate(entity)


@pytest.mark.parametrize("protocol", ["secplusv1", "drycontact"])
@pytest.mark.parametrize(("validate", "entity"), ENTITIES)
def test_rejected_with_other_protocols(
    validate: Callable[[ConfigType], None],
    entity: ConfigType,
    protocol: str,
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "protocol": protocol})
    with pytest.raises(cv.Invalid, match="requires protocol secplusv2"):
        validate(entity)


OTHER_TYPES = [
    pytest.param(switch_validate, {"type": "learn", "ratgdo_id": "hub"}, id="learn"),
    pytest.param(
        sensor_validate, {"type": "openings", "ratgdo_id": "hub"}, id="openings"
    ),
    pytest.param(select_validate, {"type": "log_level"}, id="log_level"),
]


@pytest.mark.parametrize("protocol", ["secplusv1", "drycontact"])
@pytest.mark.parametrize(("validate", "entity"), OTHER_TYPES)
def test_other_types_unaffected(
    validate: Callable[[ConfigType], None],
    entity: ConfigType,
    protocol: str,
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "protocol": protocol})
    validate(entity)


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
