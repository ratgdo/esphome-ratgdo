"""Tests for the generated code of the auto close entities: the select, the limit sensor and the
"Auto close at" text sensor."""

from pathlib import Path

import pytest

from .conftest import HUB_YAML, defines, generate_cpp

SELECT_YAML = """
select:
  - platform: ratgdo
    id: ttc_select
    type: ttc_limit
    name: Auto close time
"""
SENSOR_YAML = """
sensor:
  - platform: ratgdo
    id: ttc_limit_sensor
    type: ttc_limit
    name: Auto close limit
"""
CLOSE_AT_YAML = """
text_sensor:
  - platform: ratgdo
    id: close_at
    type: ttc_close_at
    name: Auto close at
"""


def test_select_calls(tmp_path: Path) -> None:
    """The select hands its index to the hub, and the limit and state publishers update it."""
    main = generate_cpp(tmp_path, HUB_YAML + SELECT_YAML)
    assert "::hub->set_ttc_limit_option(index);" in main
    assert "void ratgdo::publish_ttc_limit(uint16_t esphome__arg_value) {" in main
    assert (
        "void ratgdo::publish_ttc_state(ratgdo::TtcState esphome__arg_state) {" in main
    )
    assert "ratgdo::publish_ttc_limit_option(::ttc_select, ::hub, true);" in main
    assert "ratgdo::publish_ttc_limit_option(::ttc_select, ::hub, false);" in main
    assert (
        'static constexpr const char * select_options[] PROGMEM = {"Off", "1 min", '
        '"5 min", "10 min", "15 min", "20 min", "30 min", "60 min", "90 min", "Other"};'
    ) in main


def test_limit_sensor_calls(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + SENSOR_YAML)
    assert "void ratgdo::publish_ttc_limit(uint16_t esphome__arg_value) {" in main
    assert (
        "::ttc_limit_sensor->publish_state(ratgdo::ttc_seconds_float(esphome__arg_value));"
        in main
    )


def test_close_at_calls(tmp_path: Path) -> None:
    main = generate_cpp(tmp_path, HUB_YAML + CLOSE_AT_YAML)
    assert "void ratgdo::publish_ttc_countdown(uint16_t esphome__arg_value) {" in main
    assert "ratgdo::publish_ttc_close_at(::close_at, esphome__arg_value);" in main


@pytest.mark.parametrize(
    ("yaml", "limit", "state", "countdown"),
    [
        pytest.param(HUB_YAML, "0", "0", "0", id="none"),
        pytest.param(HUB_YAML + SELECT_YAML, "1", "1", "0", id="select"),
        pytest.param(HUB_YAML + SENSOR_YAML, "1", "0", "0", id="limit_sensor"),
        pytest.param(HUB_YAML + CLOSE_AT_YAML, "0", "0", "1", id="close_at"),
    ],
)
def test_ttc_observed(
    tmp_path: Path, yaml: str, limit: str, state: str, countdown: str
) -> None:
    generate_cpp(tmp_path, yaml)
    assert {
        name: defines()[name]
        for name in (
            "RATGDO_TTC_LIMIT_OBSERVED",
            "RATGDO_TTC_STATE_OBSERVED",
            "RATGDO_TTC_COUNTDOWN_OBSERVED",
        )
    } == {
        "RATGDO_TTC_LIMIT_OBSERVED": limit,
        "RATGDO_TTC_STATE_OBSERVED": state,
        "RATGDO_TTC_COUNTDOWN_OBSERVED": countdown,
    }


def test_limit_table(tmp_path: Path) -> None:
    """The select's times, for ttc_limit_options.cpp's table."""
    generate_cpp(tmp_path, HUB_YAML)
    assert defines()["RATGDO_TTC_LIMIT_MINUTES"] == "{0, 1, 5, 10, 15, 20, 30, 60, 90}"
    assert defines()["RATGDO_TTC_LIMIT_OPTION_COUNT"] == "9"
