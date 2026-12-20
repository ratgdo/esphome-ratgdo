"""Tests for the Security+ 2.0 only TTC switch, sensor, select and text sensor validation."""

from collections.abc import Callable

from esphome.config import Config
import esphome.config_validation as cv
from esphome.core import ID
import esphome.final_validate as fv
from esphome.types import ConfigType
import pytest

from components.ratgdo.select import final_validate as select_validate
from components.ratgdo.sensor import (
    CONFIG_SCHEMA as SENSOR_SCHEMA,
    final_validate as sensor_validate,
)
from components.ratgdo.switch import final_validate as switch_validate
from components.ratgdo.text_sensor import (
    CONFIG_SCHEMA as TEXT_SENSOR_SCHEMA,
    final_validate as text_sensor_validate,
)

ENTITIES = [
    pytest.param(
        switch_validate,
        {"type": "hold_auto_close", "ratgdo_id": "hub"},
        id="hold_auto_close",
    ),
    pytest.param(
        text_sensor_validate, {"type": "ttc_state", "ratgdo_id": "hub"}, id="ttc_state"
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


def _final_validate(
    validate: Callable[[ConfigType], None], entity: ConfigType, hub: ConfigType
) -> None:
    full = Config()
    full["ratgdo"] = [hub]
    full.declare_ids.append((ID(hub["id"], is_declaration=True), ["ratgdo", 0, "id"]))
    token = fv.full_config.set(full)
    try:
        validate(entity)
    finally:
        fv.full_config.reset(token)


@pytest.mark.parametrize(("validate", "entity"), ENTITIES)
def test_accepted_with_secplusv2(
    validate: Callable[[ConfigType], None], entity: ConfigType
) -> None:
    _final_validate(validate, entity, {"id": "hub", "protocol": "secplusv2"})


@pytest.mark.parametrize("protocol", ["secplusv1", "drycontact"])
@pytest.mark.parametrize(("validate", "entity"), ENTITIES)
def test_rejected_with_other_protocols(
    validate: Callable[[ConfigType], None], entity: ConfigType, protocol: str
) -> None:
    with pytest.raises(cv.Invalid, match="requires protocol secplusv2"):
        _final_validate(validate, entity, {"id": "hub", "protocol": protocol})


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
    validate: Callable[[ConfigType], None], entity: ConfigType, protocol: str
) -> None:
    _final_validate(validate, entity, {"id": "hub", "protocol": protocol})


def _close_at(**extra: str) -> ConfigType:
    return TEXT_SENSOR_SCHEMA(
        {"type": "ttc_close_at", "name": "Auto close at", "ratgdo_id": "hub", **extra}
    )


def test_close_at_is_a_timestamp_on_the_time_component() -> None:
    """Home Assistant shows a timestamp text sensor as a time; the clock is the one time
    component unless time_id names another."""
    config = _close_at()
    assert config["device_class"] == "timestamp"
    assert str(config["time_id"].type) == "time::RealTimeClock"
    assert config["time_id"].id is None  # resolved to the configured clock


def test_close_at_takes_a_time_id() -> None:
    assert _close_at(time_id="sntp_time")["time_id"].id == "sntp_time"


def test_countdown_sensor_names_its_replacement() -> None:
    with pytest.raises(cv.Invalid, match="type: ttc_close_at"):
        SENSOR_SCHEMA({"type": "ttc_countdown", "name": "x", "ratgdo_id": "hub"})


def test_state_is_diagnostic() -> None:
    config = TEXT_SENSOR_SCHEMA(
        {"type": "ttc_state", "name": "Auto close state", "ratgdo_id": "hub"}
    )
    assert config["entity_category"] == "diagnostic"
