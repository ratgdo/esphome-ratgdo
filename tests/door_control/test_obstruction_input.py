"""ObstructionInput: the obstruction sensor's pin, from its pulses to the checks loop() makes."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes
from typing import NamedTuple

import pytest

from .door import ASLEEP_SETTLE_MS

DUE_MS = 51  # a check comes once more than 50 ms have passed


class Check(NamedTuple):
    """What loop() passes on."""

    pulses: int
    elapsed_ms: int
    awake: bool
    line_high: bool


class Input:
    """The pin, low until a test changes it, and the hub's loop()."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.p = lib.oi_new()
        self.now = 0

    def close(self) -> None:
        self.lib.oi_free(self.p)

    def line(self, high: int) -> Input:
        self.lib.oi_line(self.p, high)
        return self

    def pulses(self, count: int) -> Input:
        """Low pulses, on a line that is high between them."""
        self.line(1)
        for _ in range(count):
            self.line(0).line(1)
        return self

    def loop(self, after: int = DUE_MS, *, asleep: bool = False) -> Check | None:
        """The check made after ms, which answers asleep; None when none was due."""
        self.now = (self.now + after) % 2**32
        out = (ctypes.c_uint32 * 4)()
        if not self.lib.oi_loop(self.p, self.now, int(asleep), out):
            return None
        return Check(out[0], out[1], bool(out[2]), bool(out[3]))


@pytest.fixture
def no_pin(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Input]:
    """input_obst_pin: none, at boot, setup() not run yet."""
    i = Input(door_lib("drycontact"))
    yield i
    i.close()


@pytest.fixture
def beam(no_pin: Input) -> Input:
    """A board with the pin, set up and awake, just after a check."""
    no_pin.lib.oi_wire(no_pin.p)
    no_pin.lib.oi_setup(no_pin.p)
    no_pin.loop(10_000)
    return no_pin


def test_a_check_counts_the_pulses_since_the_last(beam: Input) -> None:
    assert beam.pulses(7).loop() == Check(7, DUE_MS, awake=True, line_high=True)
    assert beam.pulses(2).loop() == Check(2, DUE_MS, awake=True, line_high=True)


def test_a_steady_high_line_has_no_pulses(beam: Input) -> None:
    beam.line(1)
    assert beam.loop() == Check(0, DUE_MS, awake=True, line_high=True)


def test_a_steady_low_line_has_no_pulses(beam: Input) -> None:
    assert beam.loop() == Check(0, DUE_MS, awake=True, line_high=False)


def test_a_check_waits_until_more_than_50_ms_have_passed(beam: Input) -> None:
    beam.pulses(3)
    assert beam.loop(DUE_MS - 1) is None
    assert beam.pulses(1).loop(1) == Check(4, DUE_MS, awake=True, line_high=True)


def test_a_late_check_tells_how_long_it_counted(beam: Input) -> None:
    assert beam.pulses(20).loop(140) == Check(20, 140, awake=True, line_high=True)
    assert beam.pulses(7).loop() == Check(7, DUE_MS, awake=True, line_high=True)


def test_a_sensor_that_read_asleep_is_not_awake_for_700_ms(beam: Input) -> None:
    beam.loop(asleep=True)
    assert beam.loop(ASLEEP_SETTLE_MS) == Check(
        0, ASLEEP_SETTLE_MS, awake=False, line_high=False
    )


def test_a_sensor_is_awake_after_more_than_700_ms(beam: Input) -> None:
    beam.loop(asleep=True)
    assert beam.loop(ASLEEP_SETTLE_MS + 1) == Check(
        0, ASLEEP_SETTLE_MS + 1, awake=True, line_high=False
    )


def test_each_check_that_reads_asleep_starts_the_700_ms_again(beam: Input) -> None:
    beam.loop(asleep=True)
    beam.loop(400, asleep=True)
    assert beam.loop(400) == Check(0, 400, awake=False, line_high=False)
    assert beam.loop(400) == Check(0, 400, awake=True, line_high=False)


def test_a_sensor_is_not_awake_yet_at_boot(no_pin: Input) -> None:
    no_pin.lib.oi_wire(no_pin.p)
    no_pin.lib.oi_setup(no_pin.p)
    assert no_pin.pulses(7).loop(ASLEEP_SETTLE_MS) == Check(
        7, ASLEEP_SETTLE_MS, awake=False, line_high=True
    )


def test_checks_go_on_when_millis_rolls_over(beam: Input) -> None:
    beam.now = 2**32 - 20
    beam.loop(0, asleep=True)
    assert beam.pulses(7).loop() == Check(7, DUE_MS, awake=False, line_high=True)
    assert beam.loop(ASLEEP_SETTLE_MS) == Check(
        0, ASLEEP_SETTLE_MS, awake=True, line_high=True
    )


def test_without_a_pin_the_line_reads_low(no_pin: Input) -> None:
    no_pin.lib.oi_setup(no_pin.p)
    assert no_pin.line(1).loop() == Check(0, DUE_MS, awake=False, line_high=False)
