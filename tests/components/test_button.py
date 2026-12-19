"""Tests for the ratgdo button platform."""

from collections.abc import Generator
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent.parent))

import esphome.config_validation as cv  # noqa: E402
from esphome.core import CORE  # noqa: E402
import esphome.final_validate as fv  # noqa: E402

from components.ratgdo.button import final_validate  # noqa: E402


@pytest.fixture(autouse=True)
def reset_core() -> Generator[None, None, None]:
    CORE.reset()
    yield
    CORE.reset()


def _final_validate(button: dict, hub: dict) -> dict:
    token = fv.full_config.set({"ratgdo": hub})
    try:
        return final_validate(button)
    finally:
        fv.full_config.reset(token)


@pytest.mark.parametrize("encoder_key", ["encoder_sensor", "encoder_pin_a"])
def test_encoder_reset_accepted_with_an_encoder(encoder_key: str) -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    assert _final_validate(button, {"id": "hub", encoder_key: "x"}) is button


def test_encoder_reset_rejected_without_an_encoder() -> None:
    button = {"type": "reset_encoder_calibration", "ratgdo_id": "hub"}
    with pytest.raises(cv.Invalid, match="requires an encoder"):
        _final_validate(button, {"id": "hub"})


def test_other_types_need_no_encoder() -> None:
    button = {"type": "sync", "ratgdo_id": "hub"}
    assert _final_validate(button, {"id": "hub"}) is button
