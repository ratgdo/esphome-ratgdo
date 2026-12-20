"""The constants door.py defines for the tests match the C++ enums they stand for."""

from __future__ import annotations

import pytest

from .door import SP2_CONSTANTS, Door


@pytest.mark.parametrize("name", sorted(SP2_CONSTANTS))
def test_constant_matches_the_build(sp2: Door, name: str) -> None:
    assert sp2.lib.dc_const(name.encode()) == SP2_CONSTANTS[name]
