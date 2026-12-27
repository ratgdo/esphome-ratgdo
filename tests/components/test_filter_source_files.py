"""Tests for the sources each build compiles: other protocols' and unused TTC files are left out."""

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
    ("types", "excluded"),
    [
        pytest.param(["log_level"], ["ratgdo_select.cpp"], id="log-level-only"),
        pytest.param(["log_level", "ttc_limit"], [], id="ttc-limit"),
    ],
)
def test_select_builds_the_auto_close_time_only_when_configured(
    types: list[str], excluded: list[str]
) -> None:
    CORE.config = {"select": [{"platform": "ratgdo", "type": t} for t in types]}
    assert select_filter() == excluded


@pytest.mark.parametrize(
    ("types", "excluded"),
    [
        pytest.param(
            ["openings"],
            ["ratgdo_distance_sensor.cpp", "ratgdo_encoder_sensor.cpp"],
            id="neither",
        ),
        pytest.param(["distance"], ["ratgdo_encoder_sensor.cpp"], id="distance"),
        pytest.param(["encoder"], ["ratgdo_distance_sensor.cpp"], id="encoder"),
        pytest.param(["distance", "encoder"], [], id="both"),
    ],
)
def test_sensor_builds_only_the_configured_classes(
    types: list[str], excluded: list[str]
) -> None:
    CORE.config = {"sensor": [{"platform": "ratgdo", "type": t} for t in types]}
    assert sensor_filter() == excluded


@pytest.mark.parametrize(
    ("types", "excluded"),
    [
        pytest.param([], ["ratgdo_switch.cpp"], id="none"),
        pytest.param(
            ["learn", "hold_auto_close"], ["ratgdo_switch.cpp"], id="plain-switches"
        ),
        pytest.param(["learn", "led"], [], id="led"),
        pytest.param(["reverse_encoder"], [], id="reverse-encoder"),
    ],
)
def test_switch_builds_its_class_only_when_configured(
    types: list[str], excluded: list[str]
) -> None:
    CORE.config = {"switch": [{"platform": "ratgdo", "type": t} for t in types]}
    assert switch_filter() == excluded
