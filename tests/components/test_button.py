"""Tests for the ratgdo button platform."""

from pathlib import Path
import re
import sys

import pytest

REPO = Path(__file__).parent.parent.parent
sys.path.insert(0, str(REPO))

from components.ratgdo.button import TYPES  # noqa: E402

RATGDO_H = (REPO / "components" / "ratgdo" / "ratgdo.h").read_text()


@pytest.mark.parametrize("call", TYPES.values())
def test_each_type_calls_a_hub_method(call: str) -> None:
    method = call.removesuffix("()")
    assert re.search(rf"\bvoid {method}\(\);", RATGDO_H), method
