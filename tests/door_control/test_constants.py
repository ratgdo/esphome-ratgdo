"""The constants door.py defines for the tests match the C++ enums they stand for."""

from __future__ import annotations

import pytest

from .door import DRY_CONSTANTS, ENCODER_CONSTANTS, SP2_CONSTANTS, Door


@pytest.mark.parametrize("name", sorted(SP2_CONSTANTS))
def test_constant_matches_the_build(sp2: Door, name: str) -> None:
    assert sp2.lib.dc_const(name.encode()) == SP2_CONSTANTS[name]


@pytest.mark.parametrize("name", sorted(DRY_CONSTANTS))
def test_dry_contact_constant_matches_the_build(dry: Door, name: str) -> None:
    assert dry.lib.dc_dry_const(name.encode()) == DRY_CONSTANTS[name]


@pytest.mark.parametrize("name", sorted(ENCODER_CONSTANTS))
def test_encoder_constant_matches_the_build(dc: Door, name: str) -> None:
    assert dc.lib.et_const(name.encode()) == ENCODER_CONSTANTS[name]
