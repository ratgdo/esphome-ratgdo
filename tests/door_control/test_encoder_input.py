"""EncoderInput: the encoder's two pins, from edges to the steps loop() takes."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

# The levels of pins A and B through one full cycle, A first: one step up
UP = ((1, 0), (1, 1), (0, 1), (0, 0))
DOWN = ((0, 1), (1, 1), (1, 0), (0, 0))
WAYS = pytest.mark.parametrize(
    ("cycle", "way"), [(UP, +1), (DOWN, -1)], ids=["up", "down"]
)


class Input:
    """The two pins; each take() looks 100 ms after the last one."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.p = lib.ei_new()
        self.now = 1000

    def close(self) -> None:
        self.lib.ei_free(self.p)

    def pins(self, *levels: tuple[int, int]) -> Input:
        """The levels in turn, with an interrupt at each."""
        for a, b in levels:
            self.lib.ei_pins(self.p, a, b)
        return self

    def take(self, after: int = 100) -> int:
        self.now += after
        return self.lib.ei_take_steps(self.p, self.now)


@pytest.fixture
def bare(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Input]:
    """The pins low and setup() not run yet."""
    i = Input(door_lib("secplus2_enc"))
    yield i
    i.close()


@pytest.fixture
def pins(bare: Input) -> Input:
    bare.lib.ei_setup(bare.p)
    return bare


@WAYS
def test_a_full_cycle_is_one_step(
    pins: Input, cycle: tuple[tuple[int, int], ...], way: int
) -> None:
    assert pins.pins(*cycle).take() == way


@WAYS
def test_part_of_a_cycle_is_no_step_until_it_ends(
    pins: Input, cycle: tuple[tuple[int, int], ...], way: int
) -> None:
    assert pins.pins(*cycle[:3]).take() == 0
    assert pins.pins(cycle[3]).take() == way


@WAYS
def test_steps_add_up_until_taken(
    pins: Input, cycle: tuple[tuple[int, int], ...], way: int
) -> None:
    assert pins.pins(*cycle * 5).take() == 5 * way
    assert pins.take() == 0


def test_steps_both_ways_cancel(pins: Input) -> None:
    assert pins.pins(*UP * 3, *DOWN * 2).take() == 1


@WAYS
def test_a_bouncing_edge_is_not_counted(
    pins: Input, cycle: tuple[tuple[int, int], ...], way: int
) -> None:
    bounce = [cycle[0], (0, 0)] * 10
    assert pins.pins(*bounce).take() == 0
    assert pins.pins(*cycle).take() == way


def test_a_jump_shows_no_direction_and_is_not_counted(pins: Input) -> None:
    """Both levels changed at once."""
    assert pins.pins(*[(1, 1), (0, 0)] * 10).take() == 0


def test_a_jump_loses_only_the_edges_it_hid(pins: Input) -> None:
    # 00 to 11 hides two of the first cycle's four edges: the second step comes two edges late
    assert pins.pins((1, 1), (0, 1), (0, 0), *UP).take() == 1
    assert pins.pins(*UP[:2]).take() == 1


def test_steps_wait_for_the_next_look(pins: Input) -> None:
    assert pins.take() == 0
    pins.pins(*UP)
    assert pins.take(after=99) == 0
    assert pins.take(after=1) == 1


def test_the_first_edge_counts_from_the_levels_at_boot(bare: Input) -> None:
    """The door stopped mid-cycle before the restart."""
    bare.pins((1, 1))
    bare.lib.ei_setup(bare.p)
    assert bare.pins((0, 1), (0, 0), (1, 0), (1, 1)).take() == 1
