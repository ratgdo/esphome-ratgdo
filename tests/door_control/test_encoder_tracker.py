"""EncoderTracker on its own: what it makes of the encoder's steps and when they came."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

# The bounds of the wait for the next step (STOPPED_WAIT_MIN_MS, STOPPED_WAIT_MAX_MS)
MIN_WAIT_MS = 2000
MAX_WAIT_MS = 10000
# The step gaps at the end of a full move: the opener slows down to land quietly
SOFT_STOP = (300, 500, 800, 1300, 2000, 2600)


class Tracker:
    """The object, with a clock that each step moves on."""

    def __init__(self, lib: ctypes.CDLL, start: int = 1000) -> None:
        self.lib = lib
        self.t = lib.et_new()
        self.now = start

    def close(self) -> None:
        self.lib.et_free(self.t)

    def step(self, steps: int, gap: int = 150) -> bool:
        """The count changes by steps, gap ms after the last time. Whether a move began."""
        self.now = (self.now + gap) % 2**32
        return bool(self.lib.et_step(self.t, steps, self.now))

    def run(self, direction: int, *gaps: int) -> list[bool]:
        """Single steps in one direction, each after its gap."""
        return [self.step(direction, gap) for gap in gaps]

    def end_move(self) -> bool:
        return bool(self.lib.et_end_move(self.t))

    def reverse(self) -> None:
        self.lib.et_set_reverse(self.t, 1)

    def moving_after(self, ms: int) -> bool:
        return bool(self.lib.et_moving_at(self.t, (self.now + ms) % 2**32))

    @property
    def moving(self) -> bool:
        return bool(self.lib.et_moving(self.t))

    @property
    def steady(self) -> bool:
        return bool(self.lib.et_steady(self.t))

    @property
    def opening(self) -> bool:
        return bool(self.lib.et_opening(self.t))

    @property
    def wait_ms(self) -> int:
        return self.lib.et_stopped_wait_ms(self.t)


@pytest.fixture(params=["drycontact_enc", "secplus1_enc", "secplus2_enc"])
def lib(
    request: pytest.FixtureRequest, door_lib: Callable[[str], ctypes.CDLL]
) -> ctypes.CDLL:
    return door_lib(request.param)


@pytest.fixture
def tracker(lib: ctypes.CDLL) -> Iterator[Tracker]:
    t = Tracker(lib)
    yield t
    t.close()


@pytest.fixture(params=[+1, -1], ids=["up", "down"])
def way(request: pytest.FixtureRequest) -> int:
    return request.param


def test_nothing_moves_before_the_first_step(tracker: Tracker) -> None:
    assert not tracker.moving
    assert not tracker.steady
    assert not tracker.moving_after(0)
    assert tracker.wait_ms == MAX_WAIT_MS


def test_only_the_first_step_begins_a_move(tracker: Tracker, way: int) -> None:
    assert tracker.run(way, 150, 150, 150) == [True, False, False]
    assert tracker.moving
    assert tracker.steady
    assert tracker.opening == (way > 0)


def test_reverse_turns_the_way_the_door_goes(tracker: Tracker, way: int) -> None:
    tracker.reverse()
    tracker.step(way)
    assert tracker.opening == (way < 0)


def test_the_step_after_the_end_of_a_move_begins_another(
    tracker: Tracker, way: int
) -> None:
    tracker.run(way, 150, 150)
    tracker.end_move()
    assert not tracker.moving
    assert tracker.step(-way)
    assert tracker.opening == (way < 0)


def test_two_steps_back_are_no_reversal(tracker: Tracker, way: int) -> None:
    tracker.run(way, 150, 150, 150)
    tracker.run(-way, 150, 150)
    assert tracker.opening == (way > 0)
    assert not tracker.steady


def test_three_steps_back_in_a_row_are_a_reversal(tracker: Tracker, way: int) -> None:
    tracker.run(way, 150, 150, 150)
    assert tracker.run(-way, 150, 150, 150) == [False, False, False]
    assert tracker.opening == (way < 0)
    assert tracker.steady


def test_a_reversal_takes_three_steps_to_turn_round_again(
    tracker: Tracker, way: int
) -> None:
    tracker.run(way, 150, 150, 150)
    tracker.run(-way, 150, 150, 150)
    tracker.run(way, 150, 150)
    assert tracker.opening == (way < 0)
    tracker.step(way)
    assert tracker.opening == (way > 0)


def test_a_step_the_right_way_starts_the_count_of_steps_back_again(
    tracker: Tracker, way: int
) -> None:
    """A magnet hovering at the sensor: never three steps back in a row."""
    tracker.run(way, 150, 150, 150)
    tracker.run(-way, 150, 150)
    tracker.step(way)
    tracker.run(-way, 150, 150)
    assert tracker.opening == (way > 0)


def test_steps_back_before_the_end_of_a_move_do_not_count_in_the_next(
    tracker: Tracker, way: int
) -> None:
    tracker.run(way, 150, 150, 150)
    tracker.run(-way, 150, 150)
    tracker.end_move()
    tracker.step(way)
    tracker.step(-way)
    assert tracker.opening == (way > 0)


def test_several_steps_in_one_update_are_one_gap(tracker: Tracker, way: int) -> None:
    """The main loop can take in more than one step at once."""
    tracker.step(3 * way)
    tracker.step(3 * way, 1500)
    assert tracker.wait_ms == 3000
    assert not tracker.end_move()


def test_moving_at_ends_two_seconds_after_the_last_step(tracker: Tracker) -> None:
    tracker.step(+1)
    assert tracker.moving_after(MIN_WAIT_MS - 1)
    assert not tracker.moving_after(MIN_WAIT_MS)
    assert tracker.moving


@pytest.mark.parametrize(
    ("gap", "wait"),
    [
        (150, 2000),
        (1000, 2000),
        (1001, 2002),
        (2600, 5200),
        (5001, 10000),
        (10000, 10000),
    ],
)
def test_wait_is_twice_the_largest_gap_within_its_bounds(
    tracker: Tracker, gap: int, wait: int
) -> None:
    tracker.run(+1, 150, 150, gap, 150)
    assert tracker.wait_ms == wait


def test_wait_outlasts_every_gap_of_a_soft_stop(tracker: Tracker, way: int) -> None:
    """The next gap is always shorter than the wait set by those before it."""
    tracker.run(way, *[150] * 20)
    waits = []
    for gap in SOFT_STOP:
        waits.append(tracker.wait_ms)
        tracker.step(way, gap)
    assert all(gap < wait for gap, wait in zip(SOFT_STOP, waits, strict=True)), waits
    assert tracker.wait_ms == 5200


def test_pause_longer_than_the_longest_wait_is_no_gap(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, MAX_WAIT_MS + 1)
    assert tracker.wait_ms == MIN_WAIT_MS


def test_gap_across_a_turn_does_not_count(tracker: Tracker) -> None:
    """The door may have paused before it turned round."""
    tracker.run(+1, 150, 150)
    tracker.step(-1, 4000)
    tracker.step(+1, 4000)
    assert tracker.wait_ms == MIN_WAIT_MS


def test_gap_before_the_first_step_of_a_move_does_not_count(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, 150, 150)
    tracker.end_move()
    tracker.run(+1, 5000, 200)
    assert tracker.wait_ms == MIN_WAIT_MS


def test_last_real_move_times_the_next_ones_first_step(tracker: Tracker) -> None:
    """Three gaps make a move real; its largest one holds until the next has one of its own."""
    tracker.run(+1, 150, 150, 1500, 150)
    assert tracker.end_move()
    assert tracker.wait_ms == 3000
    tracker.step(-1, 20000)
    assert tracker.wait_ms == 3000
    tracker.step(-1, 1200)
    assert tracker.wait_ms == 2400


def test_wobble_does_not_time_the_next_move(tracker: Tracker) -> None:
    """Three steps have two gaps: a door settling or pushed, not a move."""
    tracker.run(+1, 150, 1500, 1500, 1500, 1500)
    assert tracker.end_move()
    tracker.run(-1, 20000, 100, 100)
    assert not tracker.end_move()
    assert tracker.wait_ms == 3000


def test_end_with_no_move_is_no_move(tracker: Tracker) -> None:
    assert not tracker.end_move()
    assert not tracker.moving


def test_gaps_are_right_across_the_clock_rollover(lib: ctypes.CDLL) -> None:
    t = Tracker(lib, start=2**32 - 400)
    t.run(+1, 150, 150, 1500)
    assert t.now < 2000
    assert t.wait_ms == 3000
    assert t.moving_after(MIN_WAIT_MS - 1)
    t.close()


def test_long_move_keeps_counting_as_a_real_one(tracker: Tracker) -> None:
    """The count of gaps stops at 255 instead of starting over."""
    tracker.run(+1, *[20] * 258)
    assert tracker.end_move()
