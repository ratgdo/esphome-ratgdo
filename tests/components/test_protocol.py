"""Tests for the hub's protocol option."""

from collections.abc import Callable
from pathlib import Path

from esphome.core import CORE
import pytest

from .conftest import HUB_YAML, LIMIT_SWITCHES, generate_cpp


@pytest.mark.parametrize(
    ("options", "flag"),
    [
        pytest.param("", "-DPROTOCOL_SECPLUSV2", id="default"),
        pytest.param("  protocol: secplusv1", "-DPROTOCOL_SECPLUSV1", id="secplusv1"),
        pytest.param("  protocol: secplusv2", "-DPROTOCOL_SECPLUSV2", id="secplusv2"),
        pytest.param(LIMIT_SWITCHES, "-DPROTOCOL_DRYCONTACT", id="drycontact"),
    ],
)
def test_the_build_flag(tmp_path: Path, options: str, flag: str) -> None:
    generate_cpp(tmp_path, HUB_YAML + options)
    assert {f for f in CORE.build_flags if "PROTOCOL_" in f} == {flag}


def test_another_protocol_is_refused(refused: Callable[[str], str]) -> None:
    assert "Unknown value 'secplusv3'" in refused(HUB_YAML + "  protocol: secplusv3\n")
