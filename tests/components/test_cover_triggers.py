"""Tests for the cover's on_opening, on_closing and on_state_change automations in generated code."""

from pathlib import Path
import re

from esphome.core import CORE
import pytest

from .conftest import HUB_YAML, defines, generate_cpp

COVER = """
cover:
  - platform: ratgdo
    id: door
    name: Door
"""

TRIGGERS = """
    on_opening:
      - logger.log: "OPENING_FIRED"
    on_closing:
      - logger.log: "CLOSING_FIRED"
    on_state_change:
      - logger.log: "STATE_FIRED"
"""

TRIGGER_IDS = """
    on_opening:
      - trigger_id: opening_trigger
        then:
          - logger.log: "OPENING_FIRED"
    on_closing:
      - trigger_id: closing_trigger
        then:
          - logger.log: "CLOSING_FIRED"
    on_state_change:
      - trigger_id: state_trigger
        then:
          - logger.log: "STATE_FIRED"
"""


OPERATIONS = [
    pytest.param("OPENING", id="on_opening"),
    pytest.param("CLOSING", id="on_closing"),
]


def _generate(tmp_path: Path, triggers: str) -> str:
    return generate_cpp(tmp_path, HUB_YAML + COVER + triggers)


def _state_callbacks(main: str) -> list[str]:
    """The functions registered on the cover's state callback, in order."""
    return re.findall(r"door->add_on_state_callback\((\w+)\);", main)


def _function_body(main: str, name: str) -> str:
    match = re.search(rf"static void {name}\(\) \{{\n(.*?)\n\}}", main, re.DOTALL)
    assert match is not None, (
        f"no function {name}; ESPHome's cover codegen layout changed?"
    )
    return match.group(1)


def _entered_action(body: str, operation: str) -> str:
    """The function the state triggers run on entering ``operation``."""
    match = re.search(
        rf"current_operation == cover::COVER_OPERATION_{operation}\)+\n\s+(\w+)\(\);",
        body,
    )
    assert match is not None, (
        f"no {operation} state trigger; ESPHome's cover codegen layout changed?"
    )
    return match.group(1)


def test_no_ratgdo_trigger_objects(tmp_path: Path) -> None:
    """The cover builds none of ratgdo's old Trigger objects."""
    main = _generate(tmp_path, TRIGGERS)
    assert re.search(r"ratgdo::\w*Trigger", main) is None


@pytest.mark.parametrize("operation", OPERATIONS)
def test_uses_esphome_state_triggers(tmp_path: Path, operation: str) -> None:
    """on_opening and on_closing run from ESPHome's state triggers, once on entering the operation."""
    main = _generate(tmp_path, TRIGGERS)
    body = _function_body(main, "esphome__door__state_triggers")
    action = _entered_action(body, operation)
    assert f'"{operation}_FIRED"' in _function_body(main, action)


@pytest.mark.parametrize("operation", OPERATIONS)
def test_built_once(tmp_path: Path, operation: str) -> None:
    """on_opening and on_closing are each generated once, not by both ESPHome and ratgdo."""
    main = _generate(tmp_path, TRIGGERS)
    assert main.count(f'ESP_LOGD("main", "{operation}_FIRED")') == 1


def test_state_change_callback_without_filter(tmp_path: Path) -> None:
    """on_state_change is a second state callback that runs on every publish."""
    main = _generate(tmp_path, TRIGGERS)
    state_triggers, state_change = _state_callbacks(main)
    assert state_triggers == "esphome__door__state_triggers"
    body = _function_body(main, state_change)
    assert 'ESP_LOGD("main", "STATE_FIRED")' in body
    assert "current_operation" not in body
    assert main.count('ESP_LOGD("main", "STATE_FIRED")') == 1


def test_trigger_ids_still_accepted(tmp_path: Path) -> None:
    """Guards that old configs keep compiling: a trigger_id on any of the three keys was
    accepted when ratgdo declared its own Trigger classes, and must still validate and build."""
    main = _generate(tmp_path, TRIGGER_IDS)
    assert main.count('ESP_LOGD("main", "OPENING_FIRED")') == 1
    assert main.count('ESP_LOGD("main", "CLOSING_FIRED")') == 1
    assert main.count('ESP_LOGD("main", "STATE_FIRED")') == 1


def test_no_state_callbacks_without_triggers(tmp_path: Path) -> None:
    main = _generate(tmp_path, "")
    assert _state_callbacks(main) == []


def test_triggers_take_no_door_state_slot(tmp_path: Path) -> None:
    """The automations hook the cover's own callbacks, not the hub's door_state observable."""
    _generate(tmp_path, "")
    without = defines()
    CORE.reset()
    _generate(tmp_path, TRIGGERS)
    with_triggers = defines()
    assert (
        with_triggers["RATGDO_MAX_DOOR_STATE_SUBSCRIBERS"]
        == without["RATGDO_MAX_DOOR_STATE_SUBSCRIBERS"]
    )
