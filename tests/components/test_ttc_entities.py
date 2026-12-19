"""Tests for the Security+ 2.0 only TTC switch and text sensor validation."""

from collections.abc import Callable, Generator
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent.parent))

from esphome.config import Config  # noqa: E402
import esphome.config_validation as cv  # noqa: E402
from esphome.core import CORE, ID  # noqa: E402
import esphome.final_validate as fv  # noqa: E402
from esphome.types import ConfigType  # noqa: E402

from components.ratgdo.switch import final_validate as switch_validate  # noqa: E402
from components.ratgdo.text_sensor import final_validate as text_sensor_validate  # noqa: E402

ENTITIES = [
    pytest.param(
        switch_validate,
        {"type": "hold_auto_close", "ratgdo_id": "hub"},
        id="hold_auto_close",
    ),
    pytest.param(
        text_sensor_validate, {"type": "ttc_state", "ratgdo_id": "hub"}, id="ttc_state"
    ),
]


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None, None, None]:
    CORE.reset()
    yield
    CORE.reset()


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


@pytest.mark.parametrize("protocol", ["secplusv1", "drycontact"])
def test_other_switch_types_unaffected(protocol: str) -> None:
    switch = {"type": "learn", "ratgdo_id": "hub"}
    _final_validate(switch_validate, switch, {"id": "hub", "protocol": protocol})
