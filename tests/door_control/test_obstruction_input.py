"""ObstructionInput: the obstruction sensor's pin, from its pulses to the checks loop() makes."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes
from typing import NamedTuple

import pytest

from .door import ASLEEP_SETTLE_MS, PinInput

DUE_MS = 51  # a check comes once more than 50 ms have passed


class Check(NamedTuple):
    """What loop() passes on."""

    pulses: int
    elapsed_ms: int
    awake: bool
    line_high: bool


class Input(PinInput):
    """The pin, low until a test changes it, and the hub's loop()."""

    prefix = "oi"
    now = 0
    gap_us = 0  # the longest gap the last check was told of

    def line(self, high: int) -> Input:
        self.lib.oi_line(self.p, high)
        return self

    def pulses(self, count: int) -> Input:
        """Low pulses, on a line that is high between them."""
        self.line(1)
        for _ in range(count):
            self.line(0).line(1)
        return self

    def pulses_at(self, *us: int) -> Input:
        """A low pulse at each time."""
        for at in us:
            self.lib.oi_line_at(self.p, 1, at)
            self.lib.oi_line_at(self.p, 0, at)
        return self

    def loop(
        self, after: int = DUE_MS, *, asleep: bool = False, at_us: int | None = None
    ) -> Check | None:
        """The check made after ms, which answers asleep; None when none was due. at_us: the time in us
        then, that of the last pulse without it."""
        if at_us is not None:
            self.lib.oi_time_us(self.p, at_us)
        self.now = (self.now + after) % 2**32
        out = (ctypes.c_uint32 * 6)()
        if not self.lib.oi_loop(self.p, self.now, int(asleep), out):
            return None
        assert out[4] == self.now
        self.gap_us = out[5]
        return Check(out[0], out[1], bool(out[2]), bool(out[3]))


@pytest.fixture
def no_pin(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Input]:
    """input_obst_pin: none, at boot, setup() not run yet."""
    i = Input(door_lib("drycontact"))
    yield i
    i.close()


@pytest.fixture
def at_boot(no_pin: Input) -> Input:
    """A board with the pin, just set up."""
    no_pin.lib.oi_wire(no_pin.p)
    return no_pin.setup()


@pytest.fixture
def beam(at_boot: Input) -> Input:
    """The sensor awake, just after a check."""
    at_boot.loop(10_000)
    return at_boot


def test_a_check_counts_the_pulses_since_the_last(beam: Input) -> None:
    assert beam.pulses(7).loop() == Check(7, DUE_MS, awake=True, line_high=True)
    assert beam.pulses(2).loop() == Check(2, DUE_MS, awake=True, line_high=True)


def test_a_steady_high_line_has_no_pulses(beam: Input) -> None:
    beam.line(1)
    assert beam.loop() == Check(0, DUE_MS, awake=True, line_high=True)


def test_a_check_waits_until_more_than_50_ms_have_passed(beam: Input) -> None:
    beam.pulses(3)
    assert beam.loop(DUE_MS - 1) is None
    assert beam.pulses(1).loop(1) == Check(4, DUE_MS, awake=True, line_high=True)


def test_a_late_check_tells_how_long_it_counted(beam: Input) -> None:
    assert beam.pulses(20).loop(140) == Check(20, 140, awake=True, line_high=True)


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


def test_a_sensor_is_not_awake_yet_at_boot(at_boot: Input) -> None:
    assert at_boot.pulses(7).loop(ASLEEP_SETTLE_MS) == Check(
        7, ASLEEP_SETTLE_MS, awake=False, line_high=True
    )


def test_checks_go_on_when_millis_rolls_over(beam: Input) -> None:
    beam.now = 2**32 - 20
    beam.loop(0, asleep=True)
    assert beam.pulses(7).loop() == Check(7, DUE_MS, awake=False, line_high=True)
    assert beam.loop(ASLEEP_SETTLE_MS) == Check(
        0, ASLEEP_SETTLE_MS, awake=True, line_high=True
    )


def test_checks_go_on_past_65_s_of_uptime(beam: Input) -> None:
    """The time of the last check is kept in 16 bits."""
    beam.now = 2**16 - 20
    beam.loop(0)
    assert beam.pulses(7).loop(DUE_MS - 1) is None
    assert beam.loop(1) == Check(7, DUE_MS, awake=True, line_high=True)


def test_without_a_pin_the_line_reads_low(no_pin: Input) -> None:
    no_pin.setup()
    assert no_pin.line(1).loop() == Check(0, DUE_MS, awake=False, line_high=False)


def test_a_check_tells_the_longest_gap_between_two_pulses(beam: Input) -> None:
    beam.pulses_at(1000, 4000).loop()
    beam.pulses_at(7000, 16000, 19000).loop()
    assert beam.gap_us == 9000
    beam.pulses_at(22000, 25000).loop()
    assert beam.gap_us == 3000


def test_a_gap_still_open_is_told_up_to_the_check(beam: Input) -> None:
    beam.pulses_at(1000, 4000).loop(at_us=50000)
    assert beam.gap_us == 46000


def test_a_gap_over_two_checks_is_told_whole(beam: Input) -> None:
    beam.pulses_at(1000, 4000).loop(at_us=4000)
    beam.pulses_at(100000, 103000).loop()
    assert beam.gap_us == 96000


def test_a_gap_is_measured_when_micros_rolls_over(beam: Input) -> None:
    beam.pulses_at(2**32 - 5000, 2**32 - 2000).loop()
    beam.pulses_at(1000, 4000).loop()
    assert beam.gap_us == 3000
