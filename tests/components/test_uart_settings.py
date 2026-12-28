"""Tests for the serial line: the ESP32's UART driver and the uart: block of an ESP8266."""

from collections.abc import Callable
from pathlib import Path

import pytest

from .conftest import (
    ESP8266_YAML,
    HUB_YAML,
    LIMIT_SWITCHES,
    UART_YAML,
    defines,
    generate_cpp,
)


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


def test_an_esp32_takes_no_uart(refused: Callable[[str], str]) -> None:
    out = refused(HUB_YAML + "  uart_id: line\n" + UART_YAML + "  id: line\n")
    assert "uart_id is only used by Security+ on ESP8266" in out


def test_an_esp8266_takes_the_uart_it_names(tmp_path: Path) -> None:
    named = ESP8266_YAML + "  uart_id: line\n" + UART_YAML
    main_cpp = generate_cpp(tmp_path, named + "  id: line\n  baud_rate: 9600\n")
    assert "->set_uart(line);" in main_cpp


def test_an_esp8266_needs_a_uart(refused: Callable[[str], str]) -> None:
    assert "ESP8266 boards need a uart: block" in refused(ESP8266_YAML)


@pytest.mark.parametrize(
    ("right", "wrong", "key", "gdo_pin"),
    [
        pytest.param(
            "number: D1", "number: D5", "tx_pin", "output_gdo_pin", id="tx_number"
        ),
        pytest.param(
            "inverted: true",
            "inverted: false",
            "tx_pin",
            "output_gdo_pin",
            id="tx_inverted",
        ),
        pytest.param(
            "number: D2", "number: D5", "rx_pin", "input_gdo_pin", id="rx_number"
        ),
    ],
)
def test_the_uart_sits_on_the_openers_pins(
    refused: Callable[[str], str], right: str, wrong: str, key: str, gdo_pin: str
) -> None:
    out = refused(
        ESP8266_YAML + UART_YAML.replace(right, wrong) + "  baud_rate: 9600\n"
    )
    assert f"The uart {key} must use the {gdo_pin} with inverted: true" in out
