"""Tests for the validation of the entities only some protocols have."""

from collections.abc import Callable
from importlib import import_module

import esphome.config_validation as cv
from esphome.types import ConfigType
import pytest

SECPLUSV2_ONLY = [
    ("binary_sensor", "close_refused"),
    ("binary_sensor", "light_button"),
    ("binary_sensor", "motor"),
    ("button", "close_with_warning"),
    ("button", "query_openings"),
    ("select", "ttc_limit"),
    ("sensor", "openings"),
    ("sensor", "paired_devices_total"),
    ("sensor", "paired_devices_remotes"),
    ("sensor", "paired_devices_keypads"),
    ("sensor", "paired_devices_wall_controls"),
    ("sensor", "paired_devices_accessories"),
    ("sensor", "ttc_limit"),
    ("switch", "hold_auto_close"),
    ("switch", "learn"),
    ("text_sensor", "battery_state"),
    ("text_sensor", "ttc_close_at"),
    ("text_sensor", "ttc_state"),
]
SECPLUS_ONLY = [
    ("binary_sensor", "motion"),
    ("light", None),
    ("lock", None),
    ("button", "query_status"),
    ("number", "client_id"),
    ("number", "rolling_code_counter"),
]
EVERY_PROTOCOL = [
    ("binary_sensor", "button"),
    ("binary_sensor", "obstruction"),
    ("button", "sync"),
    ("button", "toggle_door"),
    ("number", "opening_duration"),
    ("number", "closing_duration"),
    ("number", "closing_delay"),
    ("select", "log_level"),
    ("sensor", "distance"),
    ("switch", "led"),
]


@pytest.fixture
def validate(
    set_hub: Callable[[ConfigType], None],
) -> Callable[..., None]:
    """Final validation of an entity of that platform and type with a hub of that protocol."""

    def run(platform: str, type_: str | None, protocol: str, **hub: str) -> None:
        set_hub({"id": "hub", "protocol": protocol, **hub})
        import_module(f"components.ratgdo.{platform}").FINAL_VALIDATE_SCHEMA(
            {"type": type_, "ratgdo_id": "hub"}
        )

    return run


@pytest.mark.parametrize(
    ("platform", "type_"), SECPLUSV2_ONLY + SECPLUS_ONLY + EVERY_PROTOCOL
)
def test_secplusv2_accepts(
    validate: Callable[..., None], platform: str, type_: str | None
) -> None:
    validate(platform, type_, "secplusv2")


@pytest.mark.parametrize("protocol", ["secplusv1", "drycontact"])
@pytest.mark.parametrize(("platform", "type_"), SECPLUSV2_ONLY)
def test_the_others_refuse_what_only_secplusv2_has(
    validate: Callable[..., None], platform: str, type_: str, protocol: str
) -> None:
    with pytest.raises(cv.Invalid, match=rf"{type_} .*requires protocol secplusv2"):
        validate(platform, type_, protocol)


@pytest.mark.parametrize(("platform", "type_"), SECPLUS_ONLY + EVERY_PROTOCOL)
def test_secplusv1_accepts(
    validate: Callable[..., None], platform: str, type_: str | None
) -> None:
    validate(platform, type_, "secplusv1")


@pytest.mark.parametrize(("platform", "type_"), SECPLUS_ONLY)
def test_dry_contact_refuses_what_only_security_plus_has(
    validate: Callable[..., None], platform: str, type_: str | None
) -> None:
    with pytest.raises(cv.Invalid, match="requires protocol secplusv1 or secplusv2"):
        validate(platform, type_, "drycontact")


@pytest.mark.parametrize(("platform", "type_"), EVERY_PROTOCOL)
def test_dry_contact_accepts(
    validate: Callable[..., None], platform: str, type_: str
) -> None:
    validate(platform, type_, "drycontact")


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
def test_security_plus_refuses_press_while_closing(
    validate: Callable[..., None], protocol: str
) -> None:
    with pytest.raises(cv.Invalid, match="requires protocol drycontact"):
        validate("select", "press_while_closing", protocol)


def test_dry_contact_accepts_press_while_closing(validate: Callable[..., None]) -> None:
    validate("select", "press_while_closing", "drycontact")


def test_an_encoder_refuses_press_while_closing(validate: Callable[..., None]) -> None:
    with pytest.raises(cv.Invalid, match="is for a board without an encoder"):
        validate("select", "press_while_closing", "drycontact", encoder_sensor="x")
