"""Dry contact obstruction checks: while the door closes, a check well below the sensor's learned
pulse rate is a brief beam break (someone walking through it), which the opener reverses on but
which still leaves a few pulses, so the zero-pulse obstructed check misses it."""

from __future__ import annotations

from collections.abc import Callable, Iterable

import pytest

from .door import (
    ASLEEP_SETTLE_MS,
    HOLD_MS,
    OBSTRUCTION_PULSES_LOWER_LIMIT,
    OBSTRUCTION_RATE as RATE,
    PERIOD_US,
    PULSE_AVERAGE_CHECKS as BLOCK,
    Door,
    flickers,
    learn_obstruction_rate as learn,
)

# How many 50 ms checks a reported beam break holds at most
HOLD_CHECKS = HOLD_MS // 50


@pytest.fixture(params=[False, True], ids=["forward", "reversed"])
def dc(dc: Door, request: pytest.FixtureRequest) -> Door:
    """Every encoder case also with Encoder Reverse on: the encoder counts down toward open, and
    the hold must read the door's direction the same way."""
    return dc.reverse_counting() if request.param else dc


def closing(d: Door) -> Door:
    """From the open limit, or from rest anywhere, the door starts to close."""
    d.open_limit(True).open_limit(False)
    assert d.state == "CLOSING"
    return d


def leave_open(d: Door) -> Door:
    """From the open limit, the door starts to close."""
    d.open_limit(False)
    assert d.state == "CLOSING"
    return d


def next_close(d: Door) -> Door:
    """From CLOSED, the door opens and starts the next close."""
    return closing(d.close_limit(False).wait(10000))


def sleep(d: Door) -> None:
    """The sensor reads asleep, then wakes: checks within 700 ms of the last asleep reading."""
    assert not d.beam_break(0, awake=False)


def checks(d: Door, pulses: Iterable[int]) -> list[bool]:
    """obstruction_loop() checks every 50 ms, one check for each pulse count."""
    out = []
    for count in pulses:
        out.append(d.beam_break(count))
        d.wait(50)
    return out


ENDS = [
    pytest.param(None, id="calibrated"),
    pytest.param((False, False), id="no_end"),
    pytest.param((True, False), id="closed_end_only"),
]


def closing_after_learning(dc: Door, ends: tuple[bool, bool] | None = None) -> int:
    """With an encoder, the sensor's rate learned at rest, a Close runs four steps. `ends`: the ends
    learned, None for both. Returns the mark from before the Close."""
    if ends is None:
        dc.calibrated(at=50)
    else:
        dc.load(0, 0, 50, *ends)
    dc.obstruction_sensor()
    learn(dc)
    m = dc.mark()
    dc.close().steps(4, -1, 300)
    return m


def reported_while_closing(
    dc: Door,
    blocked: int = 10,
    quiet: int = 0,
    ends: tuple[bool, bool] | None = None,
) -> int:
    """closing_after_learning(), `quiet` clear checks, then a check at `blocked` pulses reads a beam
    break, which obstruction_loop() shows as OBSTRUCTED. Returns the mark from before the Close."""
    m = closing_after_learning(dc, ends)
    assert checks(dc, [RATE] * quiet) == [False] * quiet
    assert checks(dc, [blocked]) == [True]
    dc.pin(True)
    return m


def stepping(
    dc: Door, n: int, direction: int, per_step: int, pulses: int = 10
) -> list[bool]:
    """n encoder steps (+1 open, -1 close), each after per_step checks (50 ms apart) at
    `pulses` a check; the checks' beam break results."""
    held = []
    for _ in range(n):
        held += checks(dc, [pulses] * per_step)
        dc.steps(1, direction)
    return held


def slow_reversal(dc: Door) -> list[bool]:
    """The opener counts its reversal slowly, a step up every 450 ms, the beam still blocked at
    10 pulses a check; the checks' beam break results."""
    return stepping(dc, 3, +1, 9)


def opens_then_catches_the_next_break(dc: Door, up: int, m: int) -> None:
    """The beam recovers and the door runs up to the open end, slowing into it; the next close
    still reads a 10-pulse dip as a beam break."""
    assert checks(dc, [RATE]) == [False]
    dc.soft_stop_steps(up + 6, +1).wait(6000)
    assert dc.state == "OPEN", dc.trace(m)
    dc.close().steps(4, -1, 300)
    assert dc.state == "CLOSING", dc.trace(m)
    assert checks(dc, [10]) == [True]


def test_no_beam_break_before_the_rate_is_learned(dry: Door) -> None:
    closing(dry)
    learn(dry, checks=BLOCK - 1)
    assert not dry.beam_break(2)


def test_a_dip_while_closing_is_a_beam_break(dry: Door) -> None:
    closing(dry)
    learn(dry)
    assert not dry.beam_break(13)
    assert dry.beam_break(10)
    assert dry.beam_break(12)
    # once reported, a check on the threshold holds it; one above clears it
    assert dry.beam_break(13)
    assert not dry.beam_break(14)


@pytest.mark.parametrize(
    ("move", "state"),
    [
        (lambda d: d.close_limit(True), "CLOSED"),
        (lambda d: d.close_limit(True).close_limit(False), "OPENING"),
    ],
    ids=["at_rest", "opening"],
)
def test_a_dip_while_opening_or_at_rest_is_not_a_beam_break(
    dry: Door, move: Callable[[Door], Door], state: str
) -> None:
    move(dry)
    assert dry.state == state
    learn(dry)
    assert not dry.beam_break(10)


@pytest.mark.parametrize(
    ("pulses", "awake"),
    [
        (0, True),  # a sleeping or fully blocked sensor is left to the zero-pulse check
        (
            2,
            False,
        ),  # a sensor waking up pulses unevenly; the 700 ms settle time covers it
    ],
    ids=["no_pulses", "not_settled_awake"],
)
def test_a_check_with_no_pulses_or_not_settled_awake_is_not_a_beam_break(
    dry: Door, pulses: int, awake: bool
) -> None:
    closing(dry)
    learn(dry)
    assert not dry.beam_break(pulses, awake=awake)


def test_a_beam_break_does_not_hold_into_the_next_close(dry: Door) -> None:
    """A check while the door is not closing ends a run of beam breaks, so a close that ended on
    one starts the next close without it: a check on the threshold there reads clear."""
    closing(dry)
    learn(dry)
    assert dry.beam_break(10)
    dry.close_limit(True)
    assert not dry.beam_break(RATE)
    next_close(dry)
    assert not dry.beam_break(13)


def test_a_late_check_is_normalized(dry: Door) -> None:
    """obstruction_loop() runs a check after more than 50 ms; a late one holds more pulses, and
    only the rate counts."""
    closing(dry)
    learn(dry)
    assert not dry.beam_break(16, elapsed_ms=51)
    assert not dry.beam_break(19, elapsed_ms=60)
    assert dry.beam_break(12, elapsed_ms=60)


@pytest.mark.parametrize(
    ("elapsed_ms", "low"), [(59, False), (60, True)], ids=["12.71", "12.50"]
)
def test_parts_of_a_pulse_count_in_the_rate(
    dry: Door, elapsed_ms: int, low: bool
) -> None:
    """16 pulses in 51 ms are 15.69 per check, so the threshold is 12.69."""
    closing(dry)
    learn(dry, rate=16, elapsed_ms=51)
    assert dry.beam_break(15, elapsed_ms=elapsed_ms) == low


def test_a_rate_below_the_margin_leaves_no_beam_break(dry: Door) -> None:
    """4 pulses per 150 ms are 1.3 per check, below the margin of 3: no check can be a beam break."""
    closing(dry)
    learn(dry, rate=4, elapsed_ms=150)
    assert not dry.beam_break(1)


def test_a_noisy_pin_does_not_overflow_the_rate(dry: Door) -> None:
    """2 MHz, more than the board can count."""
    closing(dry)
    learn(dry, rate=100000)
    assert not dry.beam_break(100000)
    assert dry.beam_break(99996)


def test_the_rate_follows_a_slower_sensor_while_the_door_is_at_rest(dry: Door) -> None:
    """A replaced or realigned sensor that pulses slower must not read as a beam break on every
    close from then on: checks at rest feed the rate even when they are well below it."""
    dry.close_limit(True)
    learn(dry)
    learn(dry, rate=8)
    next_close(dry)
    assert not dry.beam_break(8)
    assert dry.beam_break(4)


def test_beam_breaks_stay_out_of_the_rate(dry: Door) -> None:
    """Walk-throughs, each a few checks long, never pull the rate down however many there are."""
    closing(dry)
    learn(dry)
    for _ in range(BLOCK):
        assert all(dry.beam_break(2) for _ in range(6))
        assert not dry.beam_break(RATE)
    assert dry.beam_break(10)


def test_checks_too_sparse_to_read_clear_do_not_feed_the_rate(dry: Door) -> None:
    dry.close_limit(True)
    learn(dry)
    for _ in range(BLOCK):
        dry.beam_break(OBSTRUCTION_PULSES_LOWER_LIMIT)
    closing(dry.close_limit(False))
    assert dry.beam_break(10)


def test_a_sensor_that_slept_keeps_its_rate_for_the_next_close(dry: Door) -> None:
    """A sensor that sleeps while the opener is idle wakes at the start of every move: its rate
    carries over, so a beam break early in the close is still reported."""
    dry.close_limit(True)
    dry.close_limit(False)  # opening, sensor awake
    learn(dry)
    dry.open_limit(True)
    sleep(dry)
    leave_open(dry)
    assert dry.beam_break(4)


def test_a_slower_sensor_that_sleeps_is_learned_while_the_door_opens(dry: Door) -> None:
    """A sensor replaced or realigned to pulse slower, that sleeps at rest, gives checks to learn
    from only while the door moves: the next open takes its rate, so closes after it are right."""
    dry.close_limit(True)
    dry.close_limit(False)
    learn(dry)
    dry.open_limit(True)
    sleep(dry)
    dry.open_limit(False).wait(10000).close_limit(True)
    sleep(dry)
    dry.close_limit(False)  # opening with the slower sensor
    assert dry.state == "OPENING"
    learn(dry, rate=8)
    dry.open_limit(True)
    sleep(dry)
    leave_open(dry)
    assert not dry.beam_break(8)
    assert dry.beam_break(4)


def test_a_300ms_dip_while_closing_is_reported_throughout_and_clears(dry: Door) -> None:
    """A 200 Hz sensor (10 per check) dipping to 100 Hz for 300 ms while the door closes, as on
    the bench."""
    dry.open_limit(True)
    learn(dry, rate=10)
    leave_open(dry)
    assert checks(dry, [10] * 20) == [False] * 20
    assert checks(dry, [5] * 6) == [True] * 6
    assert checks(dry, [10] * 10) == [False] * 10


def test_a_sensor_slowing_just_before_a_close_clears_within_a_second(dry: Door) -> None:
    """The bench case: a 200 Hz sensor (10 per check) drops to 120 Hz (6 per check) 1 s before a
    close, too late for the 2 s average. Pulsing steadily below the rate for longer than anyone
    takes to walk through the beam is a slower sensor, not a beam break: it is learned and the
    rest of the 7 s close reads clear, not obstructed until the door reaches CLOSED."""
    dry.open_limit(True)
    learn(dry, rate=10)
    checks(dry, [6] * 20)  # at rest, the rate drops
    leave_open(dry)
    reported = checks(dry, [6] * 140)
    assert reported[:19] == [True] * 19, reported
    assert not any(reported[19:]), reported
    dry.close_limit(True)
    assert dry.state == "CLOSED"
    # the slower rate is the baseline now: a dip below it on the next close is still caught
    next_close(dry)
    assert dry.beam_break(2)


@pytest.mark.parametrize("phase", [0, 1, 2])
def test_a_sensor_slowing_to_the_threshold_reports_one_obstruction(
    dry: Door, phase: int
) -> None:
    """The repeat bench run: a 200 Hz sensor (10 per check) drops to 120 Hz 1 s before a close,
    and its checks count 5 to 7 against a threshold of 7. Those landing on 7 must neither restart
    the relearn nor clear the report between the others: one obstruction at most, then the rate
    is learned and the rest of the 7 s close reads clear."""
    dry.open_limit(True)
    learn(dry, rate=10)
    pattern = ([5, 6, 7] * 200)[phase:]
    checks(dry, pattern[:20])  # at rest, the rate drops
    closing(dry.open_limit(False))
    reported = checks(dry, pattern[20:160])
    events = sum(1 for a, b in zip([False, *reported], reported) if b and not a)
    assert events <= 1, reported
    assert not any(reported[40:]), reported


def test_a_slower_sensor_after_a_walk_through_is_learned_from_its_own_checks(
    dry: Door,
) -> None:
    """Someone walks through the beam, then the sensor slows to 8 per check during the same
    close. The rate is learned from the beam break checks only, not the clear checks between
    them, so the close reads clear after the first relearn instead of a second one 1 s later."""
    dry.open_limit(True)
    learn(dry)
    leave_open(dry)
    assert checks(dry, [8]) == [True]
    assert checks(dry, [RATE] * 28) == [False] * 28
    reported = checks(dry, [8] * 60)
    assert reported[:19] == [True] * 19, reported
    assert not any(reported[19:]), reported


def test_clear_checks_do_not_pull_a_relearned_rate_down(dry: Door) -> None:
    """A brief beam break, clear checks, then a near blockage: the near blockage is not learned
    (its checks alone are too few pulses), so the rate stays and a later dip is still caught."""
    dry.open_limit(True)
    learn(dry, rate=10)
    leave_open(dry)
    assert checks(dry, [2]) == [True]
    assert checks(dry, [10] * 26) == [False] * 26
    assert checks(dry, [2] * 20) == [True] * 20
    assert checks(dry, [10] * 10) == [False] * 10
    assert checks(dry, [5] * 6) == [True] * 6


def test_a_dip_then_a_near_blockage_does_not_pull_the_rate_down(dry: Door) -> None:
    """A six-check dip, clear checks, then a near blockage: the beam break checks alone are too
    few pulses to learn, so the rate stays and a later dip is still caught."""
    dry.open_limit(True)
    learn(dry, rate=10)
    leave_open(dry)
    assert checks(dry, [5] * 6) == [True] * 6
    assert checks(dry, [10] * 29) == [False] * 29
    assert checks(dry, [2] * 20) == [True] * 20
    assert checks(dry, [10] * 10) == [False] * 10
    assert checks(dry, [5] * 6) == [True] * 6


def test_a_near_blockage_held_while_closing_is_never_learned(dry: Door) -> None:
    """A beam blocked all but a pulse or two for longer than 1 s keeps reading as a beam break:
    learning a rate that low would leave no check that could read as one."""
    dry.open_limit(True)
    learn(dry, rate=10)
    closing(dry.open_limit(False))
    assert checks(dry, [2] * 60) == [True] * 60
    assert checks(dry, [10] * 10) == [False] * 10
    assert checks(dry, [5] * 6) == [True] * 6


def test_a_dip_in_an_encoder_reported_close_is_a_beam_break(dc: Door) -> None:
    """With an encoder the closing state comes from its steps, not a limit switch."""
    learn(dc)
    dc.steps(3, -1, gap=150)
    assert dc.state == "CLOSING"
    assert dc.beam_break(10)
    assert not dc.beam_break(RATE)
    dc.wait(5000)
    assert dc.state != "CLOSING"
    assert not dc.beam_break(10)


def dip_while_closing(d: Door) -> list[str]:
    """What is shown when the rate is learned at rest, then dips while the door closes."""
    d.received("OPEN").obstruction_checks(BLOCK * 50, pulses=RATE)
    d.received("CLOSING")
    m = d.mark()
    d.obstruction_checks(100, pulses=10).obstruction_checks(50, pulses=RATE)
    return d.obstructions(m)


def test_a_beam_break_is_shown_as_an_obstruction(dry: Door) -> None:
    """Through the whole obstruction check: shown while the dip lasts, then clear again."""
    assert dip_while_closing(dry) == ["OBSTRUCTED", "CLEAR"]


@pytest.mark.parametrize("protocol", ["sp1", "sp2"])
def test_security_plus_shows_no_beam_break(
    protocol: str, request: pytest.FixtureRequest
) -> None:
    """The opener reports the door it reversed: the same dip is not an obstruction."""
    assert dip_while_closing(request.getfixturevalue(protocol)) == []


def test_a_dip_after_the_encoder_counts_the_reversal_is_a_beam_break(dc: Door) -> None:
    """The encoder counts the opener's reversal before the brief beam break ends: the dip still
    reads as one, and its report cancels the wrong-way correction, so the door runs up to OPEN.
    """
    dc.obstruction_sensor().calibrated(at=50)
    learn(dc)
    m = dc.mark()
    dc.close().steps(4, -1, 300).wait(300).steps(3, +1, 150)
    assert dc.logs("Wrong direction detected (wanted close, got opening)", m), dc.trace(
        m
    )
    assert dc.beam_break(10), dc.trace(m)
    dc.pin(True)
    dc.wait(150).soft_stop_steps(51, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_a_beam_break_calls_off_the_correction_of_a_move_down(dc: Door) -> None:
    """The opener turned the closing door for the beam before the encoder saw it close: the move is over,
    and nothing sends the door down again."""
    dc.durations(15, 15).obstruction_sensor().calibrated(at=60)
    m = dc.mark()
    dc.position(0.3).wait(300).steps(4, +1, 60)
    assert dc.logs("Wrong direction", m), dc.trace(m)
    dc.obstruction_checks(100, 0, line_high=True).pin(False).wait(8000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)


def test_a_dip_while_opening_with_an_encoder_is_not_a_beam_break(dc: Door) -> None:
    """An Open runs on through the same dip: only a close, or its correction, reverses."""
    dc.obstruction_sensor().calibrated(at=50)
    learn(dc)
    m = dc.mark()
    dc.open().steps(10, +1, 150)
    assert not dc.beam_break(10), dc.trace(m)
    dc.wait(150).soft_stop_steps(40, +1).wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.states(m) == ["OPENING", "OPEN"], dc.trace(m)


def test_a_held_beam_break_ends_when_the_door_rests_so_a_slower_sensor_is_learned(
    dry: Door,
) -> None:
    """The sensor drops from 10 to 5 pulses a check during a close: too few to take as its new
    rate there, so the close reads a beam break and reverses. The hold lasts while the door
    opens, but not once it rests at OPEN: the sensor reads clear and its rate is learned, so a
    later beam break still turns the next close round.
    """
    dry.open_limit(True)
    learn(dry, rate=10)
    leave_open(dry)
    assert checks(dry, [5]) == [True]
    dry.pin(True)
    assert checks(dry, [5] * 5) == [True] * 5
    m = dry.mark()
    dry.open_limit(True)
    assert dry.state == "OPEN", dry.trace(m)
    assert checks(dry, [5]) == [False]
    dry.pin(False)  # the clear check shows CLEAR
    learn(dry, rate=5)
    leave_open(dry)
    m = dry.mark()
    assert checks(dry, [1]) == [True]
    dry.pin(True)
    assert dry.states(m) == ["OPENING"], dry.trace(m)


def test_a_blockage_held_through_the_reversal_stays_obstructed_until_the_beam_recovers(
    dry: Door,
) -> None:
    """A partial blockage drops the sensor from 16 to 10 pulses a check and stays there after the
    reversal reads OPENING, longer than SLOWER_CHECKS. It is not learned as a slower
    sensor while the door reverses: the break holds until the beam recovers. Its checks stay out
    of the learned rate too, so a later 12-pulse dip still reads as a beam break."""
    dry.open_limit(True)
    learn(dry)
    leave_open(dry)
    assert checks(dry, [10]) == [True]
    dry.pin(True)
    assert dry.state == "OPENING"
    assert checks(dry, [10] * 30) == [True] * 30
    assert checks(dry, [RATE] * BLOCK) == [False] * BLOCK
    leave_open(dry.open_limit(True))
    assert checks(dry, [12]) == [True]


def test_a_blockage_held_through_an_encoder_counted_reversal_stays_obstructed(
    dc: Door,
) -> None:
    """The encoder twin: the blockage holds while the door reverses, past SLOWER_CHECKS,
    until the beam recovers; the door then runs up to the open end, slowing into it, and the
    next close still reads a 10-pulse dip as a beam break."""
    m = reported_while_closing(dc)
    dc.steps(3, +1, 150)
    assert dc.state == "OPENING", dc.trace(m)
    held = stepping(dc, 8, +1, 3)  # 24 checks over 1.2 s, the door stepping up
    assert held == [True] * 24, dc.trace(m)
    opens_then_catches_the_next_break(dc, 38, m)


@pytest.mark.parametrize("ends", ENDS)
def test_a_blockage_held_while_the_encoder_is_slow_to_count_the_reversal(
    dc: Door, ends: tuple[bool, bool] | None
) -> None:
    """The reversal takes over 1 s to count three opposite steps, so the door still reads
    CLOSING: the blockage is not learned as the rate on its 20th check, the beam break holds
    until the beam recovers, and the next close still reads a 10-pulse dip as one. Before both
    ends are learned the door position is unknown, yet the encoder still counts the steps: the
    hold covers the slow reversal there too."""
    m = reported_while_closing(dc, ends=ends)
    held = slow_reversal(dc)
    assert dc.state == "OPENING", dc.trace(m)
    assert held == [True] * 27, dc.trace(m)
    opens_then_catches_the_next_break(dc, 45, m)


@pytest.mark.parametrize("ends", ENDS)
def test_a_slower_sensor_reported_while_the_encoder_counts_the_door_still_closing(
    dc: Door, ends: tuple[bool, bool] | None
) -> None:
    """The opener did not reverse for the report: the encoder keeps counting the door down. As
    with limit switches, the report holds through the rest of the close, nothing learned from
    it, until the door rests CLOSED; a sensor that now pulses 10 a check is learned at rest
    there, so the next close reads 10 as clear and a dip to 6 as a beam break."""
    m = reported_while_closing(dc, ends=ends)
    held = stepping(dc, 40, -1, 3)  # closing on, a step every 150 ms
    dc.soft_stop_steps(6, -1)
    held += checks(dc, [10] * 20)
    assert held == [True] * 140, dc.trace(m)
    dc.wait(6000)
    assert dc.state == "CLOSED", dc.trace(m)
    learn(dc, rate=10)
    dc.open().steps(10, +1, 150).wait(3000)
    dc.close().steps(4, -1, 300)
    assert dc.state == "CLOSING", dc.trace(m)
    assert checks(dc, [10, 6]) == [False, True], dc.trace(m)


@pytest.mark.parametrize("coast", [1, 2])
def test_a_blockage_held_through_a_coast_and_a_slow_reversal(
    dc: Door, coast: int
) -> None:
    """The opener coasts a step or two further down after the report before the reversal,
    which then takes over 1 s to count: the coast does not end the hold, so the blockage is not
    learned as the rate, and the next close still reads a 10-pulse dip as a beam break."""
    m = reported_while_closing(dc)
    held = stepping(dc, coast, -1, 3)  # coasting down, a step every 150 ms
    held += slow_reversal(dc)
    assert dc.state == "OPENING", dc.trace(m)
    assert held == [True] * (3 * coast + 27), dc.trace(m)
    opens_then_catches_the_next_break(dc, 45 + coast, m)


@pytest.mark.parametrize(
    ("pause", "states"),
    [
        pytest.param(1000, ["OPENING"], id="1.0s"),
        pytest.param(1300, ["STOPPED", "OPENING"], id="1.3s"),
        pytest.param(1500, ["STOPPED", "OPENING"], id="1.5s"),
    ],
)
def test_a_blockage_held_through_the_openers_pause_before_it_reverses(
    dc: Door, pause: int, states: list[str]
) -> None:
    """A partial blockage 750 ms after the door's last closing step: the opener stops for it and
    pauses before it reverses, and from 1.3 s on the stop watchdog (2 s after that step) reports
    the door STOPPED first. The blockage holds through the pause and the slow reversal, never
    learned as the sensor's rate at rest, until the beam recovers."""
    m = reported_while_closing(dc, quiet=15)
    reported = dc.mark()
    held = checks(dc, [10] * (pause // 50))  # the opener pauses
    for _ in range(3):  # then one step up every 450 ms
        dc.steps(1, +1)
        held += checks(dc, [10] * 9)
    assert dc.states(reported) == states, dc.trace(m)
    assert held == [True] * (pause // 50 + 27), dc.trace(m)
    opens_then_catches_the_next_break(dc, 45, m)


@pytest.mark.parametrize("every", [50, 100])
def test_a_blockage_held_while_the_door_rests_stopped_ends_after_30s(
    dc: Door, every: int
) -> None:
    """The opener never reverses: the door rests STOPPED with the sensor at 10 pulses a 50 ms
    check. The hold ends 30 s (HOLD_MS) after the report, whether obstruction_loop() checks
    every 50 ms or, running late, every 100 ms, and the rate is then learned there, so the next
    close reads 10 as clear and a dip below it as a beam break."""
    m = reported_while_closing(dc)
    assert checks(dc, [10] * 40) == [True] * 40  # past the stop watchdog
    assert dc.state == "STOPPED", dc.trace(m)
    held = []
    for _ in range((HOLD_MS + 1000) // every):  # at rest
        held.append(dc.beam_break(10 * every // 50, elapsed_ms=every))
        dc.wait(every)
    before = (HOLD_MS - 2000) // every  # the 40 checks above took 2 s of the hold
    assert held[:before] == [True] * before, dc.trace(m)
    assert held[-1000 // every :] == [False] * (1000 // every), dc.trace(m)
    learn(dc, rate=10)
    dc.close().steps(4, -1, 300)
    assert dc.state == "CLOSING", dc.trace(m)
    assert checks(dc, [10, 6]) == [False, True]


def held_then_stopped(dc: Door, blocked: int) -> Door:
    """A partial blockage at `blocked` pulses a check, reported 750 ms after the door's last
    closing step, held until the stop watchdog reports the door STOPPED, then 0.5 s more."""
    reported_while_closing(dc, blocked, quiet=15)
    assert checks(dc, [blocked] * 26) == [True] * 26  # past the stop watchdog
    assert dc.state == "STOPPED", dc.trace()
    assert checks(dc, [blocked] * 10) == [True] * 10
    return dc


def test_a_blockage_held_stopped_holds_while_the_opener_closes_on(dc: Door) -> None:
    """The opener closes on by itself after the pause, the beam still partly blocked (8 pulses a
    check against 16): the beam break holds through the close until the beam recovers, nothing
    learned from it, so the next dip is caught at once."""
    held_then_stopped(dc, 8)
    m = dc.mark()
    dc.steps(8, -1, 150)
    assert dc.state == "CLOSING", dc.trace(m)
    held = stepping(dc, 10, -1, 3, pulses=8)  # 1.5 s more, closing a step every 150 ms
    clear = stepping(dc, 6, -1, 3, pulses=RATE)  # recovered for 0.9 s
    assert dc.state == "CLOSING", dc.trace(m)
    assert held == [True] * 30, dc.trace(m)
    assert clear == [False] * 18, dc.trace(m)
    assert checks(dc, [8, 8]) == [True, True], dc.trace(m)


def test_a_blockage_carried_into_a_close_ends_30s_after_the_hold_began(
    dc: Door,
) -> None:
    """The opener closes on slowly, a step a second, with the sensor at 10 pulses a check against
    16 throughout: the hold carried into the close still ends 30 s (HOLD_MS) after the report, and
    that close then learns 10 as the sensor's rate from its own checks, so 10 reads clear and a dip
    to 6 is a beam break."""
    held_then_stopped(dc, 10)
    m = dc.mark()
    held = stepping(dc, HOLD_MS // 1000 + 3, -1, 20)
    assert dc.state == "CLOSING", dc.trace(m)
    before = HOLD_CHECKS - 100  # held until 5 s before that at least
    assert held[:before] == [True] * before, dc.trace(m)
    assert held[-20:] == [False] * 20, dc.trace(m)  # learned
    assert checks(dc, [10, 6]) == [False, True], dc.trace(m)


def test_a_slower_sensor_is_learned_at_rest_stopped_without_an_obstruction(
    dry: Door,
) -> None:
    """With no beam break reported, a door stopped mid-travel is at rest as at an end: a sensor
    that now pulses slower is learned there, and the next close reads its rate as clear."""
    dry.discrete_pins().open_limit(True)
    learn(dry)
    leave_open(dry).wait(3000).stop().wait(3000)
    assert dry.state == "STOPPED"
    learn(dry, rate=8)
    dry.close()
    assert dry.state == "CLOSING"
    assert not dry.beam_break(8)
    assert dry.beam_break(4)


def test_partial_blockages_end_to_end_without_an_encoder(dry: Door) -> None:
    """obstruction_loop()'s whole path: the rate learned at rest, a dip below it while closing to
    a position shows OBSTRUCTED, the door reports the reversal and calls off the move's
    STOP, the blockage holds 1.5 s into it and CLEAR shows once the beam recovers; the next close
    to a position reads a second break the same way."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    dry.obstruction_checks(BLOCK * 50, RATE)  # learned at rest
    for _ in range(2):
        dry.position(0.25).wait(100).open_limit(False)
        dry.obstruction_checks(1000, RATE).obstruction_checks(
            1500, 10
        )  # a 1.5 s blockage
        assert dry.state == "OPENING", dry.trace(m)
        dry.obstruction_checks(500, RATE).wait(10000).open_limit(True)
    assert dry.obstructions(m) == [
        "CLEAR",
        "OBSTRUCTED",
        "CLEAR",
        "OBSTRUCTED",
        "CLEAR",
    ], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "OPEN"] * 2, dry.trace(m)
    assert dry.actions(m) == ["CLOSE", "CLOSE"], dry.trace(m)


def test_partial_blockages_end_to_end_with_an_encoder(dc: Door) -> None:
    """The encoder twin, with the opener pausing 1.5 s before it reverses the first time, long
    enough for the stop watchdog to report STOPPED: OBSTRUCTED holds through the pause and the
    slow reversal, no wrong-way correction follows, and CLEAR shows once the beam recovers; the
    next close reads a second break the same way."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE)  # learned at rest
    dc.close().steps(4, -1, 300)
    # blocked; the opener pauses 1.5 s
    dc.obstruction_checks(750, RATE).obstruction_checks(1500, 10)
    for _ in range(3):  # then one step up every 450 ms
        dc.steps(1, +1).obstruction_checks(450, 10)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED"], dc.trace(m)
    dc.obstruction_checks(500, RATE)
    dc.soft_stop_steps(51, +1).wait(6000)
    assert dc.state == "OPEN", dc.trace(m)
    dc.close().steps(4, -1, 300).obstruction_checks(100, 10)  # a second break
    dc.steps(3, +1, 150).obstruction_checks(500, RATE)
    assert dc.obstructions(m) == [
        "CLEAR",
        "OBSTRUCTED",
        "CLEAR",
        "OBSTRUCTED",
        "CLEAR",
    ], dc.trace(m)
    assert dc.states(m) == [
        "CLOSING",
        "STOPPED",
        "OPENING",
        "OPEN",
        "CLOSING",
        "OPENING",
    ], dc.trace(m)
    assert dc.actions(m) == ["CLOSE", "CLOSE"], dc.trace(m)


def test_a_beam_break_held_while_opening_ends_30s_after_the_report(dry: Door) -> None:
    """The reversal opens for longer than 30 s with the beam still partly blocked (10 pulses a
    check against 16): the hold lasts 30 s (HOLD_MS) from the report, not less, then ends while
    the door still opens, and the sensor's rate is learned there, so the next close reads 10 as
    clear and a dip to 6 as a beam break."""
    dry.open_limit(True)
    learn(dry)
    leave_open(dry)
    assert checks(dry, [10]) == [True]
    dry.pin(True)
    held = checks(dry, [10] * (HOLD_CHECKS + 20))
    assert dry.state == "OPENING", dry.trace()
    assert held[:HOLD_CHECKS] == [True] * HOLD_CHECKS, dry.trace()
    assert held[HOLD_CHECKS:] == [False] * 20, dry.trace()
    learn(dry, rate=10)
    leave_open(dry.open_limit(True))
    assert checks(dry, [10, 6]) == [False, True]


def test_a_full_block_mid_hold_without_an_encoder_stays_obstructed(dry: Door) -> None:
    """End to end: a partial blockage reverses the door, the beam is then blocked fully (no
    pulses) for 0.5 s, partly again for 1.5 s, and then restored. OBSTRUCTED shows throughout,
    the partial checks after the full block still held, and CLEAR only once the beam is back."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    dry.obstruction_checks(BLOCK * 50, RATE)  # learned at rest
    dry.open_limit(False).obstruction_checks(500, RATE).obstruction_checks(200, 10)
    assert dry.state == "OPENING", dry.trace(m)
    dry.obstruction_checks(500, 0, line_high=True).obstruction_checks(1500, 10)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED"], dry.trace(m)
    dry.obstruction_checks(250, RATE)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


def beam_reads(d: Door, pulses: Iterable[int]) -> Door:
    """obstruction_loop()'s checks, one for each pulse count, the line high without pulses."""
    for count in pulses:
        d.obstruction_checks(50, count, line_high=True)
    return d


# The pulses each check counts (flickers())
FLICKERS = [
    pytest.param([12], id="one_check"),
    pytest.param([11, 11], id="two_checks"),
    pytest.param([8, 9, 8], id="three_checks"),
]
BREAKS = [
    pytest.param([0, 0], id="100ms"),
    pytest.param([8, 0, 8], id="100ms_over_three_checks"),
    pytest.param([11, 0, 5], id="100ms_uneven"),
]


@pytest.mark.parametrize("loss", FLICKERS)
def test_a_flickering_beam_while_closing_is_no_reversal(
    dry: Door, loss: list[int]
) -> None:
    """No gap is long enough: OBSTRUCTED shows, but the door still reads CLOSING, and a real break
    later in that close is the opener's reversal."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)  # learned at rest
    flickers(beam_reads(dry.open_limit(False), [RATE] * 10), loss)
    beam_reads(dry, [RATE] * 20)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dry.trace(m)
    assert dry.states(m) == ["CLOSING"], dry.trace(m)
    beam_reads(dry, [0] * 2)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


@pytest.mark.parametrize("loss", BREAKS)
def test_a_beam_break_of_100ms_while_closing_is_the_reversal(
    dry: Door, loss: list[int]
) -> None:
    """Someone walks through the beam, however the checks fall on it: the door reads OPENING."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)  # learned at rest
    beam_reads(beam_reads(dry.open_limit(False), [RATE] * 10), loss)
    beam_reads(dry, [RATE] * 5)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


@pytest.mark.parametrize("loss", FLICKERS)
def test_a_flickering_beam_leaves_a_moves_stop_with_an_encoder(
    dc: Door, loss: list[int]
) -> None:
    """The encoder twin, in a move to 20 % the opener carries on with: its STOP still goes out."""
    dc.durations(10, 10).obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    beam_reads(dc, [RATE] * BLOCK)  # learned at rest
    flickers(dc.position(0.2).steps(8, -1, 100), loss)
    beam_reads(dc, [RATE]).steps(18, -1, 100).wait(1000)
    assert dc.actions(m) == ["CLOSE", "STOP"], dc.trace(m)


def test_a_hold_ends_when_the_beam_clears_before_the_rate_is_learned(dry: Door) -> None:
    """A full block in the first close after boot, the sensor's rate not learned yet: the reversal
    holds it only until the beam clears, so a dip while the door still opens, right after the check
    that learned the rate, is not shown as an obstruction."""
    dry.open_limit(True)
    leave_open(dry)
    m = dry.mark()
    dry.obstruction_checks(250, RATE).obstruction_checks(250, 0, line_high=True)
    dry.obstruction_checks((BLOCK - 5) * 50, RATE).obstruction_checks(150, 10)
    assert dry.states(m) == ["OPENING"], dry.trace(m)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dry.trace(m)


def test_a_full_block_mid_hold_with_an_encoder_stays_obstructed(dc: Door) -> None:
    """The encoder twin: the full block comes before the encoder counts the slow reversal, and
    the partial blockage lasts through it."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE)  # learned at rest
    dc.close().steps(4, -1, 300).obstruction_checks(100, 10)
    dc.obstruction_checks(500, 0, line_high=True)
    for _ in range(3):  # then one step up every 450 ms, the beam partly blocked
        dc.obstruction_checks(450, 10).steps(1, +1)
    assert dc.state == "OPENING", dc.trace(m)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED"], dc.trace(m)
    dc.obstruction_checks(250, RATE)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING"], dc.trace(m)


def test_a_reversal_from_a_beam_already_blocked_is_not_corrected(dc: Door) -> None:
    """The beam is fully blocked (OBSTRUCTED) just after a Close went out; the opener starts down,
    then reverses for it. OBSTRUCTED never turns on during the close, yet the reversal is the opener's:
    no wrong-way STOP and second CLOSE go out while the beam is blocked."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE).close()
    dc.obstruction_checks(250, 0, line_high=True)
    dc.steps(4, -1, 300).wait(300).steps(4, +1, 150)
    for _ in range(10):  # opening, the beam still blocked
        dc.obstruction_checks(150, 0, line_high=True).steps(1, +1)
    dc.soft_stop_steps(40, +1).wait(6000)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED"], dc.trace(m)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_a_reversal_from_a_beam_already_blocked_cancels_a_moves_stop(dc: Door) -> None:
    """The beam is blocked just after a move to 30 % went out, before the door reads CLOSING; the
    opener reverses for it ahead of the move's deadline. The reversal cancels that deadline, as when
    the beam breaks during the close: its STOP would halt the reversal, which runs up to OPEN."""
    dc.durations(10, 10).obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE).position(0.3)
    dc.obstruction_checks(250, 0, line_high=True)
    dc.steps(11, -1, 100).wait(20)
    dc.steps(4, +1, 20).obstruction_checks(150, 0, line_high=True)
    assert not dc.timer_pending("move_to_position"), dc.trace(m)
    dc.soft_stop_steps(57, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "OPEN"], dc.trace(m)


def test_a_reversal_before_the_door_reads_closing_cancels_a_moves_stop(
    dc: Door,
) -> None:
    """The beam is blocked just after a move to 20 % went out; the opener starts down and reverses within half a
    second, before the door reads CLOSING. The reversal cancels the move's deadline all the same:
    its STOP would halt the door, which runs up to OPEN."""
    dc.durations(10, 10).obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE).position(0.2)
    dc.obstruction_checks(250, 0, line_high=True)
    dc.steps(4, -1, 60).wait(60).steps(4, +1, 60)
    assert not dc.timer_pending("move_to_position"), dc.trace(m)
    dc.soft_stop_steps(50, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.states(m) == ["OPENING", "OPEN"], dc.trace(m)


def test_a_reversal_from_a_beam_already_blocked_holds_a_partial_blockage(
    dc: Door,
) -> None:
    """As above, the beam then only partly blocked (10 pulses a check against 16) while the
    reversal opens: the checks are held as the beam break, OBSTRUCTED showing until the beam is
    restored, not learned as the sensor's rate."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE).close()
    dc.obstruction_checks(250, 0, line_high=True)
    dc.steps(4, -1, 300).wait(300).steps(4, +1, 150)
    for _ in range(14):  # opening, the beam partly blocked for 2.1 s
        dc.obstruction_checks(150, 10).steps(1, +1)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED"], dc.trace(m)
    dc.obstruction_checks(250, RATE)
    assert dc.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dc.trace(m)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)


def test_a_few_pulses_before_the_rate_is_learned_are_no_reversal(dry: Door) -> None:
    """With no rate to say how many are lost, only a check without a pulse counts."""
    closing(dry)
    m = dry.mark()
    beam_reads(dry, [2] * 5)
    assert dry.state == "CLOSING", dry.trace(m)
    beam_reads(dry, [0])
    assert dry.obstructions(m) == ["OBSTRUCTED"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_a_break_counted_at_rest_is_no_reversal_of_the_next_close(dry: Door) -> None:
    """The beam is blocked while the door is open, and stays so as the door is closed from the wall:
    one break counts once, and it did before the close."""
    dry.open_limit(True)
    beam_reads(dry, [RATE] * BLOCK + [0] * 10)
    m = dry.mark()
    beam_reads(leave_open(dry), [0] * 10)
    assert dry.states(m) == ["CLOSING"], dry.trace(m)


def test_the_gap_of_a_sleep_is_no_reversal(dry: Door) -> None:
    """The sensor wakes in the close, its pulses clear before it has settled: a beam that
    flickers after that is no reversal."""
    dry.open_limit(True)
    beam_reads(dry, [RATE] * BLOCK).obstruction_checks(500, 0, awake=False)
    leave_open(dry).obstruction_checks(ASLEEP_SETTLE_MS, RATE, awake=False)
    m = dry.mark()
    beam_reads(flickers(dry, [10]), [RATE, RATE])
    assert dry.obstructions(m) == ["OBSTRUCTED", "CLEAR"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_twenty_slow_checks_out_of_thirty_are_learned(dry: Door) -> None:
    """The first of them is the oldest of the 30 checks."""
    closing(dry)
    learn(dry)
    assert checks(dry, [10] + [RATE] * 10) == [True] + [False] * 10
    assert checks(dry, [10] * 19) == [True] * 18 + [False]


def test_the_log_shows_a_slower_sensors_rate(dry: Door) -> None:
    closing(dry)
    learn(dry)
    m = dry.mark()
    assert checks(dry, [12] * 20) == [True] * 19 + [False]
    assert dry.logs("slower than learned, 12 per check", m), dry.trace(m)


def test_a_beam_break_long_ago_does_not_count_toward_a_slower_sensor(dry: Door) -> None:
    """Five deep checks, then 30 clear ones: the sensor that slows to 12 is learned as 12, and not
    lower, so 8 still reads as a beam break."""
    closing(dry)
    learn(dry)
    assert checks(dry, [4] * 5 + [RATE] * 30) == [True] * 5 + [False] * 30
    assert checks(dry, [12] * 20) == [True] * 19 + [False]
    assert dry.beam_break(8)


def test_a_check_without_pulses_starts_the_slower_run_again(dry: Door) -> None:
    closing(dry)
    learn(dry)
    assert checks(dry, [10] * 10 + [0]) == [True] * 10 + [False]
    assert checks(dry, [10] * 20) == [True] * 19 + [False]


def test_a_check_on_the_threshold_keeps_a_reported_beam_break(dc: Door) -> None:
    """13 is the threshold: it reads clear on its own, but not after the 10 that was reported."""
    m = closing_after_learning(dc)
    dc.obstruction_checks(250, 10)
    assert dc.obstructions(m) == ["OBSTRUCTED"], dc.trace(m)
    assert checks(dc, [13]) == [True]


def test_checks_before_a_report_do_not_count_toward_a_slower_sensor(dc: Door) -> None:
    """A deep check reports the break, whose 30 s hold ends with the door still closing: the sensor
    is learned as 10 from the checks after it alone, so 6.7 still reads as a beam break."""
    m = closing_after_learning(dc)
    dc.obstruction_checks(50, 4)
    assert dc.obstructions(m) == ["OBSTRUCTED"], dc.trace(m)
    # Not checks(), whose waits would have the encoder report a stop
    assert all(dc.beam_break(10) for _ in range(HOLD_CHECKS))
    assert [dc.beam_break(10) for _ in range(19)] == [True] * 18 + [False]
    assert dc.beam_break(8, elapsed_ms=60)


def gap_read(d: Door, us: int, pulses: int = RATE - 3) -> Door:
    """One check whose longest gap is us."""
    return d.obstruction_checks(50, pulses, gap_us=us)


def test_a_gap_of_three_lost_pulses_while_closing_is_the_reversal(dry: Door) -> None:
    """Too few for the pulse count to show."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)
    beam_reads(gap_read(dry.open_limit(False), 4 * PERIOD_US), [RATE] * 5)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dry.trace(m)
    assert dry.logs("Beam reversal inferred", m) == dry.logs(
        "Beam reversal inferred (estimated beam interruption: 9 ms)", m
    ), dry.trace(m)
    assert len(dry.logs("Beam reversal inferred", m)) == 1, dry.trace(m)


@pytest.mark.parametrize("lost", [1, 2])
def test_a_gap_of_one_or_two_lost_pulses_while_closing_is_no_beam_break(
    dry: Door, lost: int
) -> None:
    """A Genie CM7600IC reversed on two only some of the time."""
    dry.open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)
    for _ in range(20):
        gap_read(leave_open(dry), (lost + 1) * PERIOD_US, RATE - lost)
    assert dry.obstructions(m) == ["CLEAR"], dry.trace(m)
    assert dry.states(m) == ["CLOSING"], dry.trace(m)


@pytest.mark.parametrize(
    ("periods", "state"),
    [(3, "CLOSING"), (4, "OPENING")],
    ids=["two_lost", "three_lost"],
)
def test_the_gap_scales_with_the_rate_of_the_sensor(
    dry: Door, periods: int, state: str
) -> None:
    """A sensor with a pulse every 7 ms: two lost pulses already leave a gap of 21 ms."""
    dry.open_limit(True)
    beam_reads(dry, [7] * BLOCK)
    gap_read(leave_open(dry), periods * 50000 // 7, 7 - (periods - 1))
    assert dry.state == state, dry.trace()


def test_a_beam_that_stays_blocked_is_one_reversal(dry: Door) -> None:
    """No pulse ends the gap, so the time since the last one counts; the next break is a new one."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)
    beam_reads(dry.open_limit(False), [RATE] * 10 + [0] * 40)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)
    assert len(dry.logs("Beam reversal inferred", m)) == 1, dry.trace(m)
    beam_reads(dry, [RATE] * 5)
    assert dry.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], dry.trace(m)
    leave_open(dry.open_limit(True))
    beam_reads(dry, [RATE] * 5 + [0])
    assert len(dry.logs("Beam reversal inferred", m)) == 2, dry.trace(m)


def test_a_gap_before_the_rate_is_learned_is_no_beam_break(dry: Door) -> None:
    closing(dry)
    m = dry.mark()
    gap_read(dry, 40000)
    assert dry.obstructions(m) == ["CLEAR"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_a_gap_at_rest_or_while_opening_is_no_beam_break(dry: Door) -> None:
    """Nor does it count toward the next close."""
    dry.close_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)
    gap_read(dry, 4 * PERIOD_US)
    gap_read(dry.close_limit(False), 4 * PERIOD_US)
    gap_read(dry.open_limit(True), 4 * PERIOD_US)
    beam_reads(leave_open(dry), [RATE] * 5)
    assert dry.obstructions(m) == ["CLEAR"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "OPEN", "CLOSING"], dry.trace(m)


def test_the_gap_of_a_break_counted_at_rest_is_no_reversal(dry: Door) -> None:
    """The pulse that ends the gap comes while the door closes, but the break was counted at rest."""
    dry.open_limit(True)
    beam_reads(dry, [RATE] * BLOCK + [0] * 10)
    m = dry.mark()
    gap_read(beam_reads(leave_open(dry), [0] * 10), 1000000)
    beam_reads(dry, [RATE] * 5)
    assert dry.states(m) == ["CLOSING"], dry.trace(m)


def test_a_check_not_settled_awake_ignores_the_gap(dry: Door) -> None:
    """The first pulse after a sleep ends a gap as long as the sleep."""
    dry.open_limit(True)
    beam_reads(dry, [RATE] * BLOCK)
    leave_open(dry).obstruction_checks(50, RATE, awake=False, gap_us=2000000)
    beam_reads(dry, [RATE] * 5)
    assert dry.state == "CLOSING", dry.trace()


def stays_blocked(d: Door, ms: int) -> Door:
    return d.obstruction_checks(ms, 0, line_high=True)


def clears_once(d: Door, m: int) -> None:
    """OBSTRUCTED never dropped out, and the beam's first pulses clear it."""
    assert d.obstructions(m) == ["CLEAR", "OBSTRUCTED"], d.trace(m)
    beam_reads(d, [5, RATE, RATE])
    assert d.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], d.trace(m)


@pytest.mark.parametrize("first", [0, 4, 13])
def test_a_beam_blocked_until_the_door_is_open_stays_obstructed(
    dry: Door, first: int
) -> None:
    """From a check that still counts `first` pulses until a minute after the door is open."""
    dry.durations(10, 10).open_limit(True)
    m = dry.mark()
    beam_reads(dry, [RATE] * BLOCK)
    beam_reads(dry.open_limit(False), [RATE] * 10 + [first])
    stays_blocked(dry, 10000)
    assert dry.state == "OPENING", dry.trace(m)
    stays_blocked(dry.open_limit(True), 60000)
    assert dry.states(m) == ["CLOSING", "OPENING", "OPEN"], dry.trace(m)
    clears_once(dry, m)


@pytest.mark.parametrize("pause", [0, 1000, 1500])
def test_a_beam_blocked_until_the_encoder_reads_open_stays_obstructed(
    dc: Door, pause: int
) -> None:
    """The opener pauses before it reverses, at 1.5 s long enough to read STOPPED."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.obstruction_checks(BLOCK * 50, RATE).close().steps(4, -1, 300)
    stays_blocked(dc.obstruction_checks(750, RATE), 50 + pause)
    for _ in range(3):
        stays_blocked(dc.steps(1, +1), 450)
    dc.soft_stop_steps(51, +1)
    stays_blocked(dc, 60000)
    assert dc.state == "OPEN", dc.trace(m)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    clears_once(dc, m)
