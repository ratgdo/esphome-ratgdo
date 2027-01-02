"""What a dry contact board with limit switches shows and keeps over a restart. The switches report their
first state during setup, before the cover's."""

from __future__ import annotations

from pathlib import Path

import pytest

from .firmware import SAVED_MS, Board, boot, replace_saved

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
number:
  - {platform: ratgdo, type: opening_duration, name: Opening duration}
  - {platform: ratgdo, type: closing_duration, name: Closing duration}
select:
  - {platform: ratgdo, type: press_while_closing, name: Press while closing}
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
        # 1 %: 0 is for a door that is closed
        assert board.wait(100).shown("Door") == pytest.approx(0.01)


def test_a_board_without_an_obstruction_pin_never_shows_the_beam_blocked(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).wait(10_000).shown("Obstruction") == 0


@pytest.mark.parametrize(
    ("name", "limit", "target"),
    [
        pytest.param("Opening duration", CLOSED_PIN, 1, id="opening"),
        pytest.param("Closing duration", OPEN_PIN, 0, id="closing"),
    ],
)
def test_a_duration_set_by_hand_tells_the_position_after_a_restart(
    library: Path, tmp_path: Path, name: str, limit: int, target: int
) -> None:
    with boot(library, tmp_path, high=[limit]) as firmware:
        board = Board(firmware).wait(2000).command(name, 20)
        assert board.wait(SAVED_MS + 2000).shown(name) == 20
    with boot(library, tmp_path, high=[limit]) as firmware:
        board = Board(firmware).wait(2000)
        assert board.shown(name) == 20
        board.command("Door", target).wait(600)
        firmware.fw_set_pin(limit, 0)
        assert board.wait(9_400).shown("Door") == pytest.approx(0.5, abs=0.1)


@pytest.mark.parametrize(
    ("name", "limits", "target"),
    [
        pytest.param("Opening duration", (CLOSED_PIN, OPEN_PIN), 1, id="opening"),
        pytest.param("Closing duration", (OPEN_PIN, CLOSED_PIN), 0, id="closing"),
    ],
)
def test_a_saved_duration_below_0_is_learned_again(
    library: Path, tmp_path: Path, name: str, limits: tuple[int, int], target: int
) -> None:
    """Such a value was learned when millis() started again at 0 during the move."""
    start, end = limits
    with boot(library, tmp_path, high=[start]) as firmware:
        Board(firmware).wait(2000).command(name, 23.5).wait(SAVED_MS)
    replace_saved(tmp_path, 23.5, -4294955)
    with boot(library, tmp_path, high=[start]) as firmware:
        board = Board(firmware).wait(2000)
        assert board.shown(name) is None  # as on a new board
        board.command("Door", target).wait(600)
        firmware.fw_set_pin(start, 0)
        board.wait(12_000)
        firmware.fw_set_pin(end, 1)
        learned = board.wait(SAVED_MS).shown(name)
    assert learned == pytest.approx(12, abs=0.5)
    with boot(library, tmp_path, high=[end]) as firmware:
        assert Board(firmware).wait(2000).shown(name) == learned


NOT_SET, REVERSES = 0, 2  # options of Press while closing


def test_press_while_closing_is_not_set_on_a_new_board(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).wait(100).shown("Press while closing") == NOT_SET


def test_press_while_closing_is_loaded_after_every_component_is_set_up(
    library: Path, tmp_path: Path
) -> None:
    """On an ESP8266 it would otherwise move the saved Wi-Fi, which is lost when a user goes back to
    a release built with an ESPHome before 2027.1.0."""
    with boot(library, tmp_path) as firmware:
        assert Board(firmware).shown("Press while closing") is None


def test_press_while_closing_is_used_after_a_restart(
    library: Path, tmp_path: Path
) -> None:
    """At Reverses the one press of an Open turns the closing door."""
    with boot(library, tmp_path) as firmware:
        Board(firmware).wait(2000).command("Press while closing", REVERSES)
        Board(firmware).wait(SAVED_MS)
    with boot(library, tmp_path, high=[OPEN_PIN]) as firmware:
        board = Board(firmware).wait(2000)
        assert board.shown("Press while closing") == REVERSES
        board.command("Opening duration", 10).command("Closing duration", 10)
        firmware.fw_set_pin(OPEN_PIN, 0)
        closing = board.wait(5000).shown("Door")
        assert board.command("Door", 1).wait(3000).shown("Door") > closing
