"""Validate the ratgdo blocks of configs saved from main before the pin change.

Each block is copied from main at a175129 (static/<board>.yaml with its
substitutions filled in, plus the base package's GDO pins and protocol), keeping
only what the ratgdo schema needs.

Main's C++ read the sensor as asleep when digital_read() != obst_sleep_low
(default false on ESP32, true on ESP8266), never inverted the pin and forced the
pull-up on ESP32. Now it is asleep when !digital_read(), with the pin's own
inverted and mode. So a resolved pin keeps main's behaviour when "asleep" lands
on the same line level and the pull-up matches.
"""

from collections.abc import Callable
import logging
from pathlib import Path
import textwrap
from typing import Any, NamedTuple

from esphome.components import esp32, esp8266
from esphome.const import PlatformFramework
from esphome.core import CORE
from esphome.yaml_util import load_yaml
import pytest
import yaml

from components.ratgdo import CONFIG_SCHEMA

DEPRECATED = "obst_sleep_low is deprecated"
GPIO4_FALLBACK = "GPIO4 on a v3.2 board needs"
ESP32_POLARITY = "ESP32 boards now read the obstruction sensor as asleep when LOW"
WARNINGS = (DEPRECATED, GPIO4_FALLBACK, ESP32_POLARITY)
STATIC = Path(__file__).parent.parent.parent / "static"

D1_MINI32 = {esp32.KEY_VARIANT: "ESP32", esp32.KEY_BOARD: "wemos_d1_mini32"}
ESP32DEV = {esp32.KEY_VARIANT: "ESP32", esp32.KEY_BOARD: "esp32dev"}
LOLIN_S2 = {esp32.KEY_VARIANT: "ESP32S2", esp32.KEY_BOARD: "lolin_s2_mini"}
D1_MINI = {esp8266.KEY_BOARD: "d1_mini"}

ESP32 = PlatformFramework.ESP32_IDF
ESP8266 = PlatformFramework.ESP8266_ARDUINO


class Pin(NamedTuple):
    """The resolved obstruction pin and the warnings logged on the way."""

    number: int
    inverted: bool
    pullup: bool
    warnings: list[str]


# ((platform, board data), ratgdo block, expected pin); the id names the board yaml
CASES = [
    # Main: obst_sleep_low: true, so asleep when the line is LOW, with the pull-up.
    # Now inverted: false reads asleep LOW too. Intended difference: no pull-up,
    # matching the plain-D7 board config (release note).
    pytest.param(
        (ESP32, D1_MINI32),
        """
        id: ratgdov25
        input_gdo_pin: D2
        output_gdo_pin: D1
        input_obst_pin: D7
        obst_sleep_low: true
        """,
        Pin(number=23, inverted=False, pullup=False, warnings=[DEPRECATED]),
        id="v25board_esp32_d1_mini",
    ),
    # The README's fix on main, added to a v2.5 ESP32 config: same as above, on the
    # default D7.
    pytest.param(
        (ESP32, D1_MINI32),
        """
        id: ratgdov25
        input_gdo_pin: D2
        output_gdo_pin: D1
        obst_sleep_low: true
        """,
        Pin(number=23, inverted=False, pullup=False, warnings=[DEPRECATED]),
        id="readme_obst_sleep_low",
    ),
    # Main: asleep when the line is HIGH, with the pull-up. The GPIO4 fallback
    # inverts the pin, so !digital_read() is also asleep HIGH, pull-up kept.
    pytest.param(
        (ESP32, ESP32DEV),
        """
        id: ratgdo32
        input_gdo_pin: GPIO21
        output_gdo_pin: GPIO17
        input_obst_pin: GPIO4
        """,
        Pin(number=4, inverted=True, pullup=True, warnings=[GPIO4_FALLBACK]),
        id="v32board",
    ),
    pytest.param(
        (ESP32, ESP32DEV),
        """
        id: ratgdo32disco
        input_gdo_pin: GPIO21
        output_gdo_pin: GPIO17
        input_obst_pin: GPIO4
        """,
        Pin(number=4, inverted=True, pullup=True, warnings=[GPIO4_FALLBACK]),
        id="v32disco",
    ),
    # Main: obst_sleep_low defaults to true on ESP8266, so asleep LOW, no pull-up.
    # Now a plain pin reads asleep LOW, no pull-up: the same.
    pytest.param(
        (ESP8266, D1_MINI),
        """
        id: ratgdov25i
        input_gdo_pin: D2
        output_gdo_pin: D1
        input_obst_pin: D7
        """,
        Pin(number=13, inverted=False, pullup=False, warnings=[]),
        id="v25iboard",
    ),
    # Main: asleep when the line is HIGH, with the pull-up. Intended difference
    # (release note, as #511 did for the v2.5 ESP32 Security+ 2.0 config): now
    # asleep LOW without the pull-up, with a warning until the end of 2027.
    pytest.param(
        (ESP32, D1_MINI32),
        """
        id: ratgdov2
        input_gdo_pin: D2
        output_gdo_pin: D4
        input_obst_pin: D7
        """,
        Pin(number=23, inverted=False, pullup=False, warnings=[ESP32_POLARITY]),
        id="v2board_esp32_d1_mini",
    ),
    pytest.param(
        (ESP32, D1_MINI32),
        """
        id: ratgdov25
        input_gdo_pin: D2
        output_gdo_pin: D1
        input_obst_pin: D7
        protocol: secplusv1
        """,
        Pin(number=23, inverted=False, pullup=False, warnings=[ESP32_POLARITY]),
        id="v25board_esp32_d1_mini_secplusv1",
    ),
    pytest.param(
        (ESP32, LOLIN_S2),
        """
        id: ratgdov2
        input_gdo_pin: "33"
        output_gdo_pin: "16"
        input_obst_pin: "11"
        """,
        Pin(number=11, inverted=False, pullup=False, warnings=[ESP32_POLARITY]),
        id="v2board_esp32_lolin_s2_mini",
    ),
]


@pytest.mark.parametrize(
    ("target", "block", "expected"),
    CASES,
)
def test_old_config_keeps_validating(
    set_core_config: Callable[..., None],
    caplog: pytest.LogCaptureFixture,
    target: tuple[PlatformFramework, dict[str, Any]],
    block: str,
    expected: Pin,
) -> None:
    set_core_config(target[0], platform_data=target[1])
    CORE.loaded_integrations.add("uart")  # the ESP8266 boards' uart: block
    with caplog.at_level(logging.WARNING):
        config = CONFIG_SCHEMA(yaml.safe_load(textwrap.dedent(block)))
    pin = config["input_obst_pin"]
    assert "obst_sleep_low" not in config
    assert pin["number"] == expected.number
    assert pin["inverted"] is expected.inverted
    assert pin["mode"]["pullup"] is expected.pullup
    assert [w for w in WARNINGS if w in caplog.text] == expected.warnings


@pytest.mark.parametrize(
    ("board_yaml", "board"),
    [
        ("v25board_esp32_d1_mini.yaml", D1_MINI32),
        ("v25board_esp32_d1_mini_secplusv1.yaml", D1_MINI32),
        ("v2board_esp32_d1_mini.yaml", D1_MINI32),
        ("v2board_esp32_lolin_s2_mini.yaml", LOLIN_S2),
    ],
)
def test_shipped_esp32_config_reads_the_pin_as_is_without_a_warning(
    set_core_config: Callable[..., None],
    caplog: pytest.LogCaptureFixture,
    board_yaml: str,
    board: dict[str, Any],
) -> None:
    """The shipped ESP32 board configs set inverted: false, so fresh copies stay quiet."""
    subs = load_yaml(STATIC / board_yaml)["substitutions"]
    set_core_config(ESP32, platform_data=board)
    with caplog.at_level(logging.WARNING):
        config = CONFIG_SCHEMA(
            {
                "id": subs["id_prefix"],
                "input_gdo_pin": subs["uart_rx_pin"],
                "output_gdo_pin": subs["uart_tx_pin"],
                "input_obst_pin": subs["input_obst_pin"],
            }
        )
    pin = config["input_obst_pin"]
    assert pin["inverted"] is False
    assert pin["mode"]["pullup"] is False
    assert [w for w in WARNINGS if w in caplog.text] == []
