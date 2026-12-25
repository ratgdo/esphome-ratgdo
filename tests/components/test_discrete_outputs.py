"""Tests for the separate Open and Close outputs, which only dry contact uses."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, LIMIT_SWITCHES, generate_cpp

DISCRETE_YAML = """\
  discrete_open_pin: GPIO26
  discrete_close_pin: GPIO27
  discrete_controls: true
"""


def test_dry_contact_gets_the_outputs(tmp_path: Path) -> None:
    code = generate_cpp(tmp_path, HUB_YAML + DISCRETE_YAML + LIMIT_SWITCHES)
    assert "hub->set_discrete_open_pin(" in code
    assert "hub->set_discrete_close_pin(" in code
    assert "hub->set_discrete_controls(true);" in code


@pytest.mark.parametrize("protocol", ["secplusv1", "secplusv2"])
def test_security_plus_accepts_the_options_and_leaves_them_out(
    tmp_path: Path, protocol: str
) -> None:
    code = generate_cpp(
        tmp_path, HUB_YAML + DISCRETE_YAML + f"  protocol: {protocol}\n"
    )
    assert "set_discrete_" not in code
