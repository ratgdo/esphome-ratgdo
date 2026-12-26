"""Tests for the baud rate and parity the ESP32's UART driver is compiled with."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, LIMIT_SWITCHES, defines, generate_cpp


@pytest.mark.parametrize(
    ("protocol", "baud_rate", "parity_bits"),
    [
        pytest.param("secplusv1", "1200", "1", id="secplusv1"),
        pytest.param("secplusv2", "9600", "0", id="secplusv2"),
    ],
)
def test_the_line_settings_of_a_serial_protocol(
    tmp_path: Path, protocol: str, baud_rate: str, parity_bits: str
) -> None:
    generate_cpp(tmp_path, HUB_YAML + f"  protocol: {protocol}\n")
    assert defines()["RATGDO_UART_BAUD_RATE"] == baud_rate
    assert defines()["RATGDO_UART_PARITY_BITS"] == parity_bits


def test_no_line_settings_for_dry_contact(tmp_path: Path) -> None:
    generate_cpp(tmp_path, HUB_YAML + LIMIT_SWITCHES)
    assert "RATGDO_UART_BAUD_RATE" not in defines()
