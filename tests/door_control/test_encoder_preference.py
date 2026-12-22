"""The saved encoder calibration over reboots and updates on an ESP8266, where a saved value's place
follows the order preferences are made in.

set_encoder_sensor() and setup_encoder_sensor() each make a preference for it, and only the second is
saved to. The real functions run against stubs/esphome/core/preferences.h, which loads as ESPHome
2026.12 does (from the preference's own place) or as 2027.1.0 does (looks for the value everywhere,
and moves it to that place). Security+ 2.0 is the build that saves the encoder's direction too.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

from .door import Door

FLASH_WORDS = 64
CALIBRATION_WORDS = 3  # the settings' two and a check
# Longer than the stopped watchdog can wait
AT_REST_MS = 12000
OTHER_VALUE = 77
# min, max, count, both ends known, direction reversed
FIRST = (0, 100, 40, 1, 1, 0)
LAST = (-5, 95, 20, 1, 1, 1)
NOTHING = (0, 0, 0, 0, 0, 0)


class Board:
    """An ESP8266 whose saved values outlive each boot. `door` is the last boot's."""

    def __init__(self, lib: ctypes.CDLL, searches: bool) -> None:
        self.lib = lib
        lib.pr_new_flash(int(searches))
        self.door = Door(lib)
        self.restart()

    def restart(self) -> None:
        """A reset: no preference is made and no encoder sensor set yet."""
        self.door.close_handle()
        self.lib.pr_reboot()
        self.door = Door(self.lib)
        self.lib.de_remove_sensor(self.door.h)

    def set_encoder_sensor(self) -> None:
        self.lib.de_set_encoder_sensor(self.door.h)

    def setup_encoder_sensor(self) -> None:
        self.lib.de_setup_encoder_sensor(self.door.h)

    def both_calls(self) -> None:
        """The rest of a boot with encoder_sensor on the hub, as on every ratgdo board."""
        self.set_encoder_sensor()
        self.setup_encoder_sensor()
        self.lib.pr_setup_complete()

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
def new_board(
    door_lib: Callable[[str], ctypes.CDLL],
) -> Iterator[Callable[[bool], Board]]:
    boards: list[Board] = []

    def make(searches: bool) -> Board:
        boards.append(Board(door_lib("secplus2_enc"), searches))
        return boards[-1]

    yield make
    for board in boards:
        board.door.close_handle()


@pytest.fixture(params=[False, True], ids=["2026.12", "2027.1.0"])
def board(request: pytest.FixtureRequest, new_board: Callable[[bool], Board]) -> Board:
    """A board on each of the two ESPHome versions."""
    return new_board(request.param)


def test_an_update_that_moves_the_saved_values_keeps_the_last_calibration(
    new_board: Callable[[bool], Board],
) -> None:
    """2027.1.0 finds what an added preference ahead of ratgdo's moved: the last one saved, not one
    from before the reboot."""
    board = new_board(True)
    board.both_calls()
    board.move_and_stop(FIRST)
    board.restart()
    board.both_calls()
    board.move_and_stop(LAST)

    board.restart()
    assert board.lib.pr_other_value() == 0  # the update's new value, made first
    board.both_calls()
    assert board.calibration == LAST, board.door.trace()


def test_the_last_calibration_comes_back_after_each_reboot(board: Board) -> None:
    board.both_calls()
    board.move_and_stop(FIRST)
    board.restart()
    board.both_calls()
    assert board.calibration == FIRST, board.door.trace()
    board.move_and_stop(LAST)
    board.restart()
    board.both_calls()
    assert board.calibration == LAST, board.door.trace()


def test_the_first_call_neither_reads_nor_writes_its_place(board: Board) -> None:
    board.both_calls()
    board.move_and_stop(FIRST)
    board.restart()
    saved = board.flash
    board.set_encoder_sensor()
    assert board.lib.pr_words_taken() == CALIBRATION_WORDS
    assert board.lib.pr_loads() == 0
    assert board.calibration == NOTHING, board.door.trace()
    # A save this early has no preference to go to
    board.lib.dc_reset_calibration(board.door.h)
    assert board.flash == saved
    # Nor does the second call, or a save after it, leave anything in the first one's place
    board.setup_encoder_sensor()
    board.lib.pr_setup_complete()
    board.move_and_stop(LAST)
    assert board.flash[:CALIBRATION_WORDS] == [0] * CALIBRATION_WORDS


def test_a_value_saved_after_the_calibration_keeps_its_place(board: Board) -> None:
    """The two calls take two places, as they always have: 2026.12 loses a value that moves."""
    board.both_calls()
    assert board.lib.pr_words_taken() == 2 * CALIBRATION_WORDS
    assert board.lib.pr_other_value() == 0
    board.lib.pr_save_other_value(OTHER_VALUE)
    assert board.flash[2 * CALIBRATION_WORDS] == OTHER_VALUE
    board.move_and_stop(FIRST)
    board.restart()
    board.both_calls()
    assert board.lib.pr_other_value() == OTHER_VALUE


def test_the_encoder_sensor_alone_loads_the_calibration(board: Board) -> None:
    """Without encoder_sensor on the hub only the sensor's setup() runs, which takes one place."""
    board.setup_encoder_sensor()
    board.lib.pr_setup_complete()
    assert board.lib.pr_words_taken() == CALIBRATION_WORDS
    board.move_and_stop(FIRST)
    board.restart()
    board.setup_encoder_sensor()
    assert board.calibration == FIRST, board.door.trace()
