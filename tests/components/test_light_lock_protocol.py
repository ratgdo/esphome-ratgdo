"""Tests for the validation of the light and the lock, which dry contact does not have."""

from collections.abc import Callable

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

from components.ratgdo.light import final_validate as light_validate
from components.ratgdo.lock import final_validate as lock_validate

PLATFORMS = [
    pytest.param(light_validate, id="light"),
    pytest.param(lock_validate, id="lock"),
]


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
@pytest.mark.parametrize("validate", PLATFORMS)
def test_accepted_with_security_plus(
    validate: Callable[[ConfigType], None],
    protocol: str,
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "protocol": protocol})
    validate({"ratgdo_id": "hub"})


@pytest.mark.parametrize("validate", PLATFORMS)
def test_rejected_with_dry_contact(
    validate: Callable[[ConfigType], None],
    set_hub: Callable[[ConfigType], None],
) -> None:
    set_hub({"id": "hub", "protocol": "drycontact"})
    with pytest.raises(cv.Invalid, match="requires protocol secplusv1 or secplusv2"):
        validate({"ratgdo_id": "hub"})
