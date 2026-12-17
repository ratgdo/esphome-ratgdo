"""Tests for the ratgdo sensor platform."""

from pathlib import Path
import re
import sys

import pytest

REPO = Path(__file__).parent.parent.parent
sys.path.insert(0, str(REPO))

from components.ratgdo.sensor import PUBLISHERS  # noqa: E402

RATGDO_H = (REPO / "components" / "ratgdo" / "ratgdo.h").read_text()


@pytest.mark.parametrize("key", PUBLISHERS)
def test_each_published_type_has_a_hub_publisher_setter(key) -> None:
    """The generated function is passed to set_<type>_publisher()."""
    assert re.search(
        rf"\bvoid set_{key}_publisher\(void \(\*fn\)\(uint(8|16)_t\)\)", RATGDO_H
    ), key
