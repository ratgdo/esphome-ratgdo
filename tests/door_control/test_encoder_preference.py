"""The saved encoder calibration over reboots and updates on an ESP8266, where a saved value's place
follows the order preferences are made in, and a load looks for a value that moved.

The real setup_encoder_sensor() runs against ESPHome's own search, over the saved words of
stubs/esphome/core/preferences.h. A Security+ build saves the encoder's direction too.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

from .door import Door

FLASH_WORDS = 64
CALIBRATION_WORDS = 3  # the settings' two and a check
# Releases before ESPHome 2027.1.0 made a second preference for the calibration, never saved to, ahead of it
OLD_RELEASE = CALIBRATION_WORDS
# Longer than the stopped watchdog can wait
AT_REST_MS = 12000
OTHER_VALUE = 77
# min, max, count, both ends known, direction reversed
FIRST = (0, 100, 40, 1, 1, 0)
LAST = (-5, 95, 20, 1, 1, 1)
NOTHING = (0, 0, 0, 0, 0, 0)


class Board:
    """An ESP8266 whose saved values outlive each boot. `door` is the last boot's."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        lib.pr_new_flash()
        self.door = Door(lib)
        self.restart()

    def restart(self) -> None:
        """A reset: no preference is made yet."""
        self.door.close_handle()
        self.lib.pr_reboot()
        self.door = Door(self.lib)

    def setup(self, words_ahead: int = 0) -> int:
        """The rest of a boot, with other preferences of so many words made first. Another
        component's value, made and loaded last, is returned."""
        self.lib.pr_take_words(words_ahead)
        self.lib.de_setup_encoder_sensor(self.door.h)
        other = self.lib.pr_other_value()
        self.lib.pr_setup_complete()
        return other

    def move_and_stop(self, at: tuple[int, int, int, int, int, int]) -> None:
        """The door, its calibration now this one, comes to rest at its count, which saves it."""
        minimum, maximum, count, min_cal, max_cal, reverse = at
        self.door.load(
            minimum, maximum, count - 10, min_cal, max_cal, reverse=bool(reverse)
        )
        self.door.steps(10, +1, 150).wait(AT_REST_MS)
        assert self.calibration == at, self.door.trace()
        assert self.door.since(0, "save"), self.door.trace()

    @property
    def calibration(self) -> tuple[int, ...]:
        """What ratgdo works with now, as FIRST and LAST list it."""
        lib = self.lib
        fields = (
            lib.dc_enc_min,
            lib.dc_enc_max,
            lib.dc_enc_last,
            lib.dc_enc_min_cal,
            lib.dc_enc_max_cal,
            lib.dc_reverse,
        )
        return tuple(int(field(self.door.h)) for field in fields)

    @property
    def flash(self) -> list[int]:
        return [self.lib.pr_word(at) for at in range(FLASH_WORDS)]


@pytest.fixture
def board(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Board]:
    board = Board(door_lib("secplus2_enc"))
    yield board
    board.door.close_handle()


def test_the_last_calibration_comes_back_after_each_reboot(board: Board) -> None:
    board.setup()
    board.move_and_stop(FIRST)
    board.restart()
    board.setup()
    assert board.calibration == FIRST, board.door.trace()
    board.move_and_stop(LAST)
    board.restart()
    board.setup()
    assert board.calibration == LAST, board.door.trace()


@pytest.mark.parametrize(
    ("before", "after"),
    [(OLD_RELEASE, 0), (0, 2), (2, 0)],
    ids=["from a release before 2027.1.0", "value added", "value removed"],
)
def test_an_update_that_moves_the_saved_values_keeps_them(
    board: Board, before: int, after: int
) -> None:
    """The last calibration saved, not one from before the reboot, and the value saved after it."""
    board.setup(before)
    board.move_and_stop(FIRST)
    board.restart()
    board.setup(before)
    board.move_and_stop(LAST)
    board.lib.pr_save_other_value(OTHER_VALUE)

    board.restart()
    assert board.setup(after) == OTHER_VALUE
    assert board.calibration == LAST, board.door.trace()
    board.restart()
    assert board.setup(after) == OTHER_VALUE
    assert board.calibration == LAST, board.door.trace()


def test_a_save_before_the_load_writes_nothing(board: Board) -> None:
    board.setup()
    board.move_and_stop(FIRST)
    board.restart()
    saved = board.flash
    assert board.calibration == NOTHING, board.door.trace()
    board.lib.dc_reset_calibration(board.door.h)
    assert board.flash == saved
