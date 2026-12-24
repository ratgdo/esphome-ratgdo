"""A dry contact board whose limit switches report their first state during setup, before the cover's."""

from __future__ import annotations

from pathlib import Path

import pytest

from .firmware import HERE, Board, boot, build_firmware

YAML = """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
cover:
  - {{platform: ratgdo, name: Door}}
binary_sensor:
  - {{platform: gpio, id: open_limit, pin: 4, trigger_on_initial_state: true}}
  - platform: gpio
    id: close_limit
    pin: {{number: 5, inverted: {closed}}}
    trigger_on_initial_state: true
"""


@pytest.mark.parametrize(
    ("closed", "position"),
    [
        pytest.param("true", 0, id="closed"),
        # Nothing reports the door here: ESPHome's default stays
        pytest.param("false", 1, id="between_the_limits"),
    ],
)
def test_the_cover_after_boot(tmp_path: Path, closed: str, position: int) -> None:
    library = build_firmware(
        YAML.format(closed=closed), HERE / "hub_only.cpp", tmp_path
    )
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).wait(500).shown("Door") == position
        assert Board(firmware).wait(2000).shown("Door") == position
