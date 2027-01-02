"""Tests for the sources each build compiles: those its config does not use are left out."""

from collections.abc import Callable

from esphome.const import PlatformFramework
from esphome.core import CORE
import pytest

from components.ratgdo import FILTER_SOURCE_FILES as hub_filter
from components.ratgdo.select import FILTER_SOURCE_FILES as select_filter
from components.ratgdo.sensor import FILTER_SOURCE_FILES as sensor_filter
from components.ratgdo.switch import FILTER_SOURCE_FILES as switch_filter
from components.ratgdo.text_sensor import FILTER_SOURCE_FILES as text_sensor_filter


@pytest.mark.parametrize(
    ("protocol", "excluded"),
    [
        pytest.param(
            "secplusv2",
            {"secplus1.cpp", "dry_contact.cpp", "line_release_esp8266.cpp"},
            id="secplusv2",
        ),
        pytest.param(
            "secplusv1",
            {
                "secplus2.cpp",
                "hub_secplus2.cpp",
                "ttc_limit_options.cpp",
                "dry_contact.cpp",
                "line_release_esp8266.cpp",
            },
            id="secplusv1",
        ),
        pytest.param(
            "drycontact",
            {
                "secplus1.cpp",
                "secplus2.cpp",
                "hub_secplus2.cpp",
                "ttc_limit_options.cpp",
                "ratgdo_uart_esp32.cpp",
                "line_release_esp8266.cpp",
            },
            id="drycontact",
        ),
    ],
)
def test_hub_leaves_out_what_the_protocol_does_not_use(
    set_core_config: Callable[..., None], protocol: str, excluded: set[str]
) -> None:
    set_core_config(PlatformFramework.ESP32_IDF)
    CORE.config = {
        "ratgdo": {"protocol": protocol, "encoder_sensor": "encoder"},
        "binary_sensor": [{"platform": "ratgdo", "type": "vehicle_detected"}],
    }
    assert set(hub_filter()) == excluded


def test_hub_leaves_out_the_encoder_pins_without_an_encoder(
    set_core_config: Callable[..., None],
) -> None:
    set_core_config(PlatformFramework.ESP32_IDF)
    CORE.config = {"ratgdo": {"protocol": "secplusv2"}}
    assert "encoder_input.cpp" in hub_filter()


def test_hub_leaves_out_the_vehicle_code_without_a_vehicle_sensor(
    set_core_config: Callable[..., None],
) -> None:
    set_core_config(PlatformFramework.ESP32_IDF)
    CORE.config = {
        "ratgdo": {"protocol": "secplusv2"},
        "binary_sensor": [{"platform": "ratgdo", "type": "motion"}],
    }
    assert "hub_vehicle.cpp" in hub_filter()


@pytest.mark.parametrize(
    ("types", "excluded"),
    [
        pytest.param(
            ["ttc_state"],
            ["ratgdo_text_sensor.cpp", "ttc_close_at.cpp"],
            id="no-close-at",
        ),
        pytest.param(["ttc_state", "ttc_close_at"], [], id="close-at"),
    ],
)
def test_text_sensor_builds_close_at_only_when_configured(
    types: list[str], excluded: list[str]
) -> None:
    """Only ratgdo's text sensors count, not another platform's with the same type name."""
    CORE.config = {
        "text_sensor": [
            *({"platform": "ratgdo", "type": t} for t in types),
            {"platform": "template", "type": "ttc_close_at"},
        ]
    }
    assert text_sensor_filter() == excluded


@pytest.mark.parametrize(
    ("platform", "source_filter", "types", "excluded"),
    [
        (
            "select",
            select_filter,
            ["log_level"],
            ["ratgdo_select.cpp", "press_while_closing_select.cpp"],
        ),
        (
            "select",
            select_filter,
            ["log_level", "ttc_limit"],
            ["press_while_closing_select.cpp"],
        ),
        ("select", select_filter, ["press_while_closing"], ["ratgdo_select.cpp"]),
        ("sensor", sensor_filter, ["encoder"], ["ratgdo_distance_sensor.cpp"]),
        ("sensor", sensor_filter, ["distance"], []),
        (
            "switch",
            switch_filter,
            ["learn", "hold_auto_close"],
            ["ratgdo_switch.cpp", "ratgdo_reverse_encoder_switch.cpp"],
        ),
        (
            "switch",
            switch_filter,
            ["learn", "led"],
            ["ratgdo_reverse_encoder_switch.cpp"],
        ),
        ("switch", switch_filter, ["reverse_encoder"], ["ratgdo_switch.cpp"]),
        ("switch", switch_filter, ["reverse_encoder", "led"], []),
    ],
)
def test_platform_builds_only_the_sources_of_its_types(
    platform: str,
    source_filter: Callable[[], list[str]],
    types: list[str],
    excluded: list[str],
) -> None:
    CORE.config = {platform: [{"platform": "ratgdo", "type": t} for t in types]}
    assert source_filter() == excluded
