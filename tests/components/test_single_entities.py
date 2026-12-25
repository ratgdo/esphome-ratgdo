"""Tests for the entities a hub has only one of: the light and the lock."""

from collections.abc import Callable
from pathlib import Path

import pytest

from .conftest import HUB_YAML, generate_cpp

ONE = """
{platform}:
  - platform: ratgdo
    name: First
"""
ANOTHER = """  - platform: ratgdo
    name: Second
"""


@pytest.mark.parametrize("platform", ["light", "lock"])
def test_one_is_accepted(tmp_path: Path, platform: str) -> None:
    generate_cpp(tmp_path, HUB_YAML + ONE.format(platform=platform))


@pytest.mark.parametrize("platform", ["light", "lock"])
def test_a_second_one_is_refused(refused: Callable[[str], str], platform: str) -> None:
    output = refused(HUB_YAML + ONE.format(platform=platform) + ANOTHER)
    assert f"Only one RATGDO {platform} is allowed" in output
