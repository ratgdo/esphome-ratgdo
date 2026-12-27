"""EncoderTracker on its own: the encoder's steps and their times, the ends and the position."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes

import pytest

from .door import (
    SOFT_STOP_GAPS,
    STOPPED_WAIT_MAX_MS,
    STOPPED_WAIT_MIN_MS,
    enum_name,
    known_bug,
)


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

    def load(self, low: int, high: int, count: int, bits: tuple[int, int]) -> None:
        self.lib.et_load(self.t, low, high, count, *bits)

    def ends(self, low: int, high: int, count: int = 0) -> None:
        """Both ends learned, the count at count."""
        self.load(low, high, count, (1, 1))

    @property
    def settings(self) -> tuple[int, ...]:
        out = (ctypes.c_int * 5)()
        self.lib.et_settings(self.t, out)
        return tuple(out)

    def count_to(self, count: int) -> int:
        return self.lib.et_count_to(self.t, count)

    def reset(self) -> None:
        self.lib.et_reset(self.t)

    def learn_end(self, *, lower: bool) -> None:
        self.lib.et_learn_end(self.t, lower)

    def past_end(self, *, decreasing: bool) -> bool:
        return bool(self.lib.et_past_end(self.t, decreasing))

    @property
    def end_here(self) -> str:
        return enum_name(self.lib, "DoorState", self.lib.et_end_here(self.t))

    @property
    def calibrated(self) -> bool:
        return bool(self.lib.et_calibrated(self.t))

    @property
    def ends_known(self) -> bool:
        return bool(self.lib.et_ends_known(self.t))

    @property
    def outside_ends(self) -> bool:
        return bool(self.lib.et_outside_ends(self.t))

    @property
    def position(self) -> float:
        return self.lib.et_position(self.t)

    @property
    def moving_position(self) -> float:
        return self.lib.et_moving_position(self.t)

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
    assert tracker.wait_ms == STOPPED_WAIT_MAX_MS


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
    assert tracker.moving_after(STOPPED_WAIT_MIN_MS - 1)
    assert not tracker.moving_after(STOPPED_WAIT_MIN_MS)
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
    for gap in SOFT_STOP_GAPS:
        waits.append(tracker.wait_ms)
        tracker.step(way, gap)
    assert all(gap < wait for gap, wait in zip(SOFT_STOP_GAPS, waits, strict=True)), (
        waits
    )
    assert tracker.wait_ms == 5200


def test_pause_longer_than_the_longest_wait_is_no_gap(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, STOPPED_WAIT_MAX_MS + 1)
    assert tracker.wait_ms == STOPPED_WAIT_MIN_MS


def test_gap_across_a_turn_does_not_count(tracker: Tracker) -> None:
    """The door may have paused before it turned round."""
    tracker.run(+1, 150, 150)
    tracker.step(-1, 4000)
    tracker.step(+1, 4000)
    assert tracker.wait_ms == STOPPED_WAIT_MIN_MS


def test_gap_before_the_first_step_of_a_move_does_not_count(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, 150, 150)
    tracker.end_move()
    tracker.run(+1, 5000, 200)
    assert tracker.wait_ms == STOPPED_WAIT_MIN_MS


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
    assert t.moving_after(STOPPED_WAIT_MIN_MS - 1)
    t.close()


def test_long_move_keeps_counting_as_a_real_one(tracker: Tracker) -> None:
    """The count of gaps stops at 255 instead of starting over."""
    tracker.run(+1, *[20] * 258)
    assert tracker.end_move()


def test_count_to_gives_the_steps_since_the_last_count(tracker: Tracker) -> None:
    assert [tracker.count_to(c) for c in (3, 3, 1, -2)] == [3, 0, -2, -3]
    assert tracker.settings[2] == -2


def test_ends_are_learned_where_the_count_is(tracker: Tracker) -> None:
    tracker.count_to(-7)
    tracker.learn_end(lower=True)
    assert tracker.settings == (-7, 0, -7, 1, 0)
    assert not tracker.ends_known
    tracker.count_to(9)
    tracker.learn_end(lower=False)
    assert tracker.settings == (-7, 9, 9, 1, 1)
    assert tracker.ends_known
    assert tracker.calibrated


def test_end_known_tells_the_two_ends_apart(lib: ctypes.CDLL, tracker: Tracker) -> None:
    tracker.learn_end(lower=False)
    assert lib.et_end_known(tracker.t, False)
    assert not lib.et_end_known(tracker.t, True)


def test_ends_at_one_count_are_no_calibration(tracker: Tracker) -> None:
    tracker.ends(4, 4, 4)
    assert tracker.ends_known
    assert not tracker.calibrated


@pytest.mark.parametrize(
    ("count", "end", "position", "moving_position"),
    [
        (-3, "STOPPED", 0.0, 0.0),
        (-1, "CLOSED", 0.0, 0.0),
        (0, "CLOSED", 0.0, 0.0),
        (1, "CLOSED", 0.1, 0.0),
        (2, "STOPPED", 0.2, 0.2),
        (5, "STOPPED", 0.5, 0.5),
        (8, "STOPPED", 0.8, 0.8),
        (9, "OPEN", 0.9, 1.0),
        (10, "OPEN", 1.0, 1.0),
        (11, "OPEN", 1.0, 1.0),
        (13, "STOPPED", 1.0, 1.0),
    ],
)
def test_where_the_count_puts_the_door(
    tracker: Tracker,
    count: int,
    end: str,
    position: float,
    moving_position: float,
) -> None:
    """At an end within a step of it; moving, the position is the end's already there."""
    tracker.ends(0, 10, count)
    assert tracker.end_here == end
    assert tracker.position == pytest.approx(position)
    assert tracker.moving_position == pytest.approx(moving_position)


@pytest.mark.parametrize(
    ("count", "end", "position", "moving_position"),
    [
        (1, "OPEN", 0.9, 1.0),
        (3, "STOPPED", 0.7, 0.7),
        (9, "CLOSED", 0.1, 0.0),
        (13, "STOPPED", 0.0, 0.0),
    ],
)
def test_where_the_count_puts_a_reversed_door(
    tracker: Tracker,
    count: int,
    end: str,
    position: float,
    moving_position: float,
) -> None:
    """The upper count is its closed end."""
    tracker.ends(0, 10, count)
    tracker.reverse()
    assert tracker.end_here == end
    assert tracker.position == pytest.approx(position)
    assert tracker.moving_position == pytest.approx(moving_position)


@pytest.mark.parametrize(
    ("high", "count", "end", "moving_position"),
    [(1, 0, "CLOSED", 0.0), (1, 1, "OPEN", 1.0), (2, 1, "CLOSED", 0.0)],
)
def test_ends_a_step_or_two_apart(
    tracker: Tracker, high: int, count: int, end: str, moving_position: float
) -> None:
    """The nearer end counts, and as near to both the closed one."""
    tracker.ends(0, high, count)
    assert tracker.end_here == end
    assert tracker.moving_position == moving_position


@pytest.mark.parametrize(
    ("count", "below", "above"),
    [(-1, True, False), (0, False, False), (11, False, True)],
)
def test_past_end_is_the_end_the_door_moves_towards(
    tracker: Tracker, count: int, below: bool, above: bool
) -> None:
    tracker.ends(0, 10, count)
    assert tracker.past_end(decreasing=True) == below
    assert tracker.past_end(decreasing=False) == above


@pytest.mark.parametrize(
    ("count", "bits", "outside"),
    [
        (-1, (1, 1), True),
        (0, (1, 1), False),
        (10, (1, 1), False),
        (11, (1, 1), True),
        (-1, (0, 1), False),
        (11, (1, 0), False),
    ],
)
def test_outside_ends_asks_only_the_ends_learned(
    tracker: Tracker, count: int, bits: tuple[int, int], outside: bool
) -> None:
    tracker.load(0, 10, count, bits)
    assert tracker.outside_ends == outside


def test_reset_forgets_the_ends_and_counts_from_zero(tracker: Tracker) -> None:
    tracker.ends(-3, 10, 6)
    tracker.reset()
    assert tracker.settings == (0, 0, 0, 0, 0)
    assert not tracker.ends_known


def test_reset_keeps_the_move_and_the_direction_learned(
    tracker: Tracker, way: int
) -> None:
    tracker.reverse()
    tracker.run(way, 150, 150)
    tracker.reset()
    assert tracker.moving
    assert tracker.opening == (way < 0)


def test_forget_move_leaves_none(lib: ctypes.CDLL, tracker: Tracker) -> None:
    tracker.step(+1)
    lib.et_forget_move(tracker.t)
    assert not tracker.moving


def test_gaps_of_a_move_forgotten_do_not_count_in_the_next(
    lib: ctypes.CDLL, tracker: Tracker
) -> None:
    tracker.run(+1, 150, 150, 150, 150)
    lib.et_forget_move(tracker.t)
    tracker.step(-1)
    assert not tracker.end_move()


@pytest.mark.parametrize("bits", [(0, 0), (1, 0), (0, 1), (1, 1)])
def test_settings_come_back_as_saved(tracker: Tracker, bits: tuple[int, int]) -> None:
    tracker.load(-300, 32000, -5, bits)
    assert tracker.settings == (-300, 32000, -5, *bits)


FORGOTTEN = known_bug("Security+ 1.0 forgets the learned direction at a restart")


@pytest.mark.parametrize(
    ("secplus", "saved"),
    [
        ("secplus1_enc", 0),
        ("secplus1_enc", 1),
        pytest.param("secplus1_enc", 2, marks=FORGOTTEN),
        pytest.param("secplus1_enc", 3, marks=FORGOTTEN),
        pytest.param("secplus1_enc", 6, marks=FORGOTTEN),
        pytest.param("secplus1_enc", 7, marks=FORGOTTEN),
        ("secplus2_enc", 0),
        ("secplus2_enc", 1),
        ("secplus2_enc", 2),
        ("secplus2_enc", 3),
        ("secplus2_enc", 6),
        ("secplus2_enc", 7),
    ],
    indirect=["secplus"],
)
def test_secplus_saves_the_direction_with_the_lower_end(
    secplus: Tracker, saved: int
) -> None:
    """Bit 1 is direction known, bit 2 reversed."""
    secplus.load(0, 10, 0, (saved, 1))
    assert secplus.settings == (0, 10, 0, saved, 1)
    secplus.step(+1)
    assert secplus.opening == (saved < 4)


def test_secplus_saves_no_direction_it_does_not_know(secplus: Tracker) -> None:
    secplus.reverse()
    assert secplus.settings == (0, 0, 0, 0, 0)


def test_dry_contact_neither_saves_nor_loads_a_direction(
    door_lib: Callable[[str], ctypes.CDLL],
) -> None:
    """The Encoder Reverse switch restores it."""
    t = Tracker(door_lib("drycontact_enc"))
    t.load(0, 10, 0, (7, 1))
    assert t.settings == (0, 10, 0, 1, 1)
    t.step(+1)
    assert t.opening
    t.close()


def test_two_steps_the_same_way_are_moving_steadily(tracker: Tracker, way: int) -> None:
    def steadily(after: int = 0) -> bool:
        return bool(tracker.lib.et_moving_steadily_at(tracker.t, tracker.now + after))

    tracker.step(way)
    assert not steadily()
    tracker.step(way)
    assert steadily(STOPPED_WAIT_MIN_MS - 1)
    assert not steadily(STOPPED_WAIT_MIN_MS)
    tracker.step(-way)
    assert not steadily()


def test_steps_from_rest_are_counted_both_ways(tracker: Tracker) -> None:
    tracker.lib.et_rest_at(tracker.t, 5)
    tracker.count_to(7)
    assert tracker.lib.et_steps_from_rest(tracker.t) == 2
    tracker.count_to(2)
    assert tracker.lib.et_steps_from_rest(tracker.t) == 3


def test_reset_keeps_the_steps_from_rest(tracker: Tracker) -> None:
    tracker.lib.et_rest_at(tracker.t, 5)
    tracker.count_to(7)
    tracker.reset()
    assert tracker.lib.et_steps_from_rest(tracker.t) == 2


def _run_with_a_stop(tracker: Tracker, coast_ms: int, *, start: int = 1000) -> None:
    """A move at 150 ms a step, a Stop at its end, and a last step coast_ms after the Stop."""
    tracker.now = start
    tracker.run(+1, 150, 150, 150, 150)
    tracker.lib.et_stop_sent(tracker.t, tracker.now)
    tracker.step(+1, coast_ms)


def test_no_stop_was_sent(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, 150)
    assert not tracker.lib.et_take_stop_sent(tracker.t)


@pytest.mark.parametrize("start", [1000, 2**32 - 700], ids=["", "rollover"])
@pytest.mark.parametrize("coast_ms", [1, 1000, 2000])
def test_door_stops_by_the_stop_sent(
    tracker: Tracker, coast_ms: int, start: int
) -> None:
    _run_with_a_stop(tracker, coast_ms, start=start)
    assert tracker.lib.et_take_stop_sent(tracker.t)
    assert not tracker.lib.et_take_stop_sent(tracker.t)


def test_stop_sent_after_the_last_step_counts(tracker: Tracker) -> None:
    tracker.run(+1, 150, 150, 150)
    tracker.lib.et_stop_sent(tracker.t, tracker.now + 500)
    assert tracker.lib.et_take_stop_sent(tracker.t)


def test_door_that_went_on_past_its_coast_stopped_by_itself(tracker: Tracker) -> None:
    """The wall button restarted it: many steps after the Stop."""
    _run_with_a_stop(tracker, 150)
    tracker.run(+1, *[150] * 13)
    assert not tracker.lib.et_take_stop_sent(tracker.t)
    assert not tracker.lib.et_take_stop_sent(tracker.t)


@pytest.mark.parametrize(("steps", "by_the_stop"), [(10, True), (11, False)])
def test_door_can_coast_as_long_as_the_stopped_wait(
    tracker: Tracker, steps: int, by_the_stop: bool
) -> None:
    """At 200 ms a step the wait is 2 s: ten steps."""
    tracker.run(+1, 200, 200, 200)
    tracker.lib.et_stop_sent(tracker.t, tracker.now)
    tracker.run(+1, *[200] * steps)
    assert bool(tracker.lib.et_take_stop_sent(tracker.t)) == by_the_stop


def test_stop_sent_at_time_zero_counts(tracker: Tracker) -> None:
    tracker.lib.et_stop_sent(tracker.t, 0)
    assert tracker.lib.et_take_stop_sent(tracker.t)


def test_position_stop_is_taken_once(tracker: Tracker) -> None:
    assert not tracker.lib.et_take_position_stop(tracker.t)
    tracker.lib.et_position_stop_sent(tracker.t)
    assert tracker.lib.et_take_position_stop(tracker.t)
    assert not tracker.lib.et_take_position_stop(tracker.t)


def test_position_stop_called_off_is_not_taken(tracker: Tracker) -> None:
    tracker.lib.et_position_stop_sent(tracker.t)
    tracker.lib.et_position_stop_called_off(tracker.t)
    assert not tracker.lib.et_take_position_stop(tracker.t)


def test_first_update_is_taken_once(tracker: Tracker) -> None:
    assert tracker.lib.et_take_first_update(tracker.t)
    assert not tracker.lib.et_take_first_update(tracker.t)


@pytest.fixture
def dry(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Tracker]:
    t = Tracker(door_lib("drycontact_enc"))
    yield t
    t.close()


def test_press_called_off_goes_back_to_the_intent_sent(dry: Tracker) -> None:
    dry.lib.et_intend(dry.t, +1)
    dry.lib.et_intent_sent(dry.t)
    dry.lib.et_intend(dry.t, -1)
    assert dry.lib.et_intended(dry.t) == -1
    dry.lib.et_intent_called_off(dry.t)
    assert dry.lib.et_intended(dry.t) == +1


@pytest.mark.parametrize("intent", [-1, 0, +1])
def test_every_intent_sent_is_kept(dry: Tracker, intent: int) -> None:
    """The one sent has two bits, sign included."""
    dry.lib.et_intend(dry.t, intent)
    dry.lib.et_intent_sent(dry.t)
    dry.lib.et_intend(dry.t, 1 - abs(intent))
    dry.lib.et_intent_called_off(dry.t)
    assert dry.lib.et_intended(dry.t) == intent


def test_last_opening_holds_after_the_move(dry: Tracker, way: int) -> None:
    dry.run(way, 150, 150)
    assert dry.lib.et_last_opening(dry.t) == (way > 0)
    dry.end_move()
    assert dry.lib.et_last_opening(dry.t) == (way > 0)
    dry.reverse()
    assert dry.lib.et_last_opening(dry.t) == (way < 0)


def test_last_opening_is_the_moves_way_not_the_last_steps(
    dry: Tracker, way: int
) -> None:
    dry.run(way, 150, 150)
    dry.step(-way)
    assert dry.lib.et_last_opening(dry.t) == (way > 0)


@pytest.fixture(params=["secplus1_enc", "secplus2_enc"])
def secplus(
    request: pytest.FixtureRequest, door_lib: Callable[[str], ctypes.CDLL]
) -> Iterator[Tracker]:
    t = Tracker(door_lib(request.param))
    yield t
    t.close()


def _direction_new(t: Tracker, after: int = 0) -> bool:
    return bool(t.lib.et_direction_new(t.t, t.now + after))


def test_direction_is_new_from_the_first_step_until_reported(
    secplus: Tracker, way: int
) -> None:
    assert not _direction_new(secplus)
    secplus.run(way, 150, 150)
    assert _direction_new(secplus, STOPPED_WAIT_MIN_MS)
    assert not _direction_new(secplus, STOPPED_WAIT_MIN_MS + 1)
    secplus.lib.et_direction_reported(secplus.t)
    secplus.step(way)
    assert not _direction_new(secplus)


def test_reversal_makes_the_direction_new_again(secplus: Tracker, way: int) -> None:
    secplus.run(way, 150, 150)
    secplus.lib.et_direction_reported(secplus.t)
    secplus.run(-way, 150, 150)
    assert not _direction_new(secplus)
    secplus.step(-way)
    assert _direction_new(secplus)


def test_step_the_other_way_makes_the_direction_unsure(
    secplus: Tracker, way: int
) -> None:
    secplus.run(way, 150, 150)
    secplus.step(-way)
    assert not _direction_new(secplus)
