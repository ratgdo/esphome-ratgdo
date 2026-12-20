"""Tests for the cover's on_opening, on_closing and on_state_change automations in generated code."""

from pathlib import Path
import re

from esphome.__main__ import generate_cpp_contents
from esphome.config import read_config
from esphome.core import CORE

COMPONENTS = Path(__file__).parents[2] / "components"

HEADER = f"""
esphome:
  name: test
esp32:
  board: esp32dev
  framework:
    type: esp-idf
external_components:
  - source:
      type: local
      path: {COMPONENTS}
logger:
ratgdo:
  id: hub
  output_gdo_pin: GPIO17
  input_gdo_pin: GPIO21
  input_obst_pin:
    number: GPIO4
    inverted: true
    mode: INPUT_PULLUP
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


def _generate(tmp_path: Path, triggers: str) -> str:
    path = tmp_path / "test.yaml"
    path.write_text(HEADER + triggers)
    CORE.config_path = path
    CORE.config = read_config({})
    assert CORE.config is not None, "the test config failed validation"
    generate_cpp_contents(CORE.config)
    return CORE.cpp_global_section + CORE.cpp_main_section


def _state_callbacks(main: str) -> list[str]:
    """The functions registered on the cover's state callback, in order."""
    return re.findall(r"door->add_on_state_callback\((\w+)\);", main)


def _function_body(main: str, name: str) -> str:
    match = re.search(rf"static void {name}\(\) \{{\n(.*?)\n\}}", main, re.DOTALL)
    assert match is not None, name
    return match.group(1)


def test_no_ratgdo_trigger_objects(tmp_path: Path) -> None:
    """No automation builds a Trigger object, ratgdo's or another."""
    main = _generate(tmp_path, TRIGGERS)
    assert "Trigger" not in main


def _entered_action(body: str, operation: str) -> str:
    """The function the state triggers run on entering ``operation``."""
    match = re.search(
        rf"current_operation == cover::COVER_OPERATION_{operation}\)\)\)\n\s+(\w+)\(\);",
        body,
    )
    assert match is not None, operation
    return match.group(1)


def test_opening_uses_esphome_state_triggers(tmp_path: Path) -> None:
    """on_opening runs from ESPHome's state triggers, once on entering OPENING."""
    main = _generate(tmp_path, TRIGGERS)
    body = _function_body(main, "esphome__door__state_triggers")
    action = _entered_action(body, "OPENING")
    assert '"OPENING_FIRED"' in _function_body(main, action)


def test_closing_uses_esphome_state_triggers(tmp_path: Path) -> None:
    """on_closing runs from ESPHome's state triggers, once on entering CLOSING."""
    main = _generate(tmp_path, TRIGGERS)
    body = _function_body(main, "esphome__door__state_triggers")
    action = _entered_action(body, "CLOSING")
    assert '"CLOSING_FIRED"' in _function_body(main, action)


def test_opening_closing_built_once(tmp_path: Path) -> None:
    """Each of on_opening and on_closing is generated once, not by both ESPHome and ratgdo."""
    main = _generate(tmp_path, TRIGGERS)
    assert main.count('ESP_LOGD("main", "OPENING_FIRED")') == 1
    assert main.count('ESP_LOGD("main", "CLOSING_FIRED")') == 1


def test_state_change_callback_without_filter(tmp_path: Path) -> None:
    """on_state_change is a second state callback that runs on every publish."""
    main = _generate(tmp_path, TRIGGERS)
    callbacks = _state_callbacks(main)
    assert callbacks[0] == "esphome__door__state_triggers"
    assert len(callbacks) == 2
    body = _function_body(main, callbacks[1])
    assert 'ESP_LOGD("main", "STATE_FIRED")' in body
    assert "current_operation" not in body
    assert main.count('ESP_LOGD("main", "STATE_FIRED")') == 1


def test_trigger_ids_still_accepted(tmp_path: Path) -> None:
    """Configs that name a trigger_id on any of the three keys still validate and build."""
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
    without = {d.name: str(d.value) for d in CORE.defines}
    CORE.reset()
    _generate(tmp_path, TRIGGERS)
    with_triggers = {d.name: str(d.value) for d in CORE.defines}
    assert (
        with_triggers["RATGDO_MAX_DOOR_STATE_SUBSCRIBERS"]
        == without["RATGDO_MAX_DOOR_STATE_SUBSCRIBERS"]
    )
