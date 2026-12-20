"""Tests for the ratgdo button platform."""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent.parent))

import esphome.config_validation as cv  # noqa: E402
import esphome.final_validate as fv  # noqa: E402

from components.ratgdo.button import final_validate  # noqa: E402


def _final_validate(button: dict, hub: dict) -> dict:
    fv.full_config.get()["ratgdo"] = hub
    return final_validate(button)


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
