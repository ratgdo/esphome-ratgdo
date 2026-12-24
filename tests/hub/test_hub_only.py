"""A config with the hub and no entity: ESPHome copies only the components a config loads."""

from __future__ import annotations

import ctypes

YAML = """
ratgdo:
  id: hub
  protocol: secplusv2
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
"""


def test_a_hub_without_entities_compiles_and_asks_the_opener(
    firmware: ctypes.CDLL,
) -> None:
    firmware.fw_run(2000)
    assert firmware.fw_sent(ctypes.create_string_buffer(256), 256) > 0
