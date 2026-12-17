"""Tests for the ratgdo binary sensor platform."""

from pathlib import Path
import re
import sys

import pytest

REPO = Path(__file__).parent.parent.parent
sys.path.insert(0, str(REPO))

from components.ratgdo.binary_sensor import TYPES  # noqa: E402

RATGDO_H = (REPO / "components" / "ratgdo" / "ratgdo.h").read_text()


@pytest.mark.parametrize(("key", "type_"), TYPES.items())
def test_each_type_has_a_hub_publisher_setter(key, type_) -> None:
    """The generated function is passed to set_<type>_publisher(), which takes the type's state."""
    assert re.search(
        rf"\bvoid set_{key}_publisher\(void \(\*fn\)\({type_.state}\)\)", RATGDO_H
    ), key
