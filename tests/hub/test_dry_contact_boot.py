"""A dry contact board whose limit switches report their first state during setup, before the cover's."""

from __future__ import annotations

from pathlib import Path

import pytest

from .firmware import SAVED_MS, Board, boot

OPEN_PIN, CLOSED_PIN = 4, 5

YAML = """
ratgdo:
  id: hub
  protocol: drycontact
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: none
  dry_contact_open_sensor: open_limit
  dry_contact_close_sensor: close_limit
cover:
  - {platform: ratgdo, name: Door}
binary_sensor:
  - {platform: gpio, id: open_limit, pin: 4, trigger_on_initial_state: true}
  - {platform: gpio, id: close_limit, pin: 5, trigger_on_initial_state: true}
  - {platform: ratgdo, type: obstruction, name: Obstruction}
"""


@pytest.mark.parametrize(
    ("reached", "position"),
    [
        pytest.param([CLOSED_PIN], 0, id="closed"),
        pytest.param([OPEN_PIN], 1, id="open"),
        # Nothing reports the door here: ESPHome's default stays
        pytest.param([], 1, id="between_the_limits"),
    ],
)
def test_the_cover_after_boot(
    library: Path, tmp_path: Path, reached: list[int], position: int
) -> None:
    with boot(library, tmp_path, high=reached) as firmware:
        assert Board(firmware).wait(500).shown("Door") == position
        assert Board(firmware).wait(2000).shown("Door") == position


def test_a_limit_switch_wins_over_the_saved_position(
    library: Path, tmp_path: Path
) -> None:
    """The door was closed while ratgdo was off, and opens again."""
    with boot(library, tmp_path, high=[OPEN_PIN]) as firmware:
        assert Board(firmware).wait(SAVED_MS + 2000).shown("Door") == 1
    with boot(library, tmp_path, high=[CLOSED_PIN]) as firmware:
        board = Board(firmware).wait(2000)
        firmware.fw_set_pin(CLOSED_PIN, 0)
        assert board.wait(100).shown("Door") == 0


def test_a_board_without_an_obstruction_pin_never_shows_the_beam_blocked(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).wait(10_000).shown("Obstruction") == 0
