"""Dry contact obstruction checks: while the door closes, a check well below the sensor's learned
pulse rate is a brief beam break (someone walking through it), which the opener reverses on but
which still leaves a few pulses, so the zero-pulse obstructed check misses it."""

from __future__ import annotations

from .door import Door

RATE = 16.0  # pulses per 50 ms check, as measured on a Genie sensor
BLOCK = 40  # checks per learned block average


def learn(d: Door, rate: float = RATE, checks: int = BLOCK) -> None:
    for _ in range(checks):
        assert not d.beam_break(rate)


def closing(d: Door) -> Door:
    return d.open_limit(True).open_limit(False)


def test_no_beam_break_before_the_rate_is_learned(dry: Door) -> None:
    closing(dry)
    learn(dry, checks=BLOCK - 1)
    assert not dry.beam_break(2)


def test_a_dip_while_closing_is_a_beam_break(dry: Door) -> None:
    closing(dry)
    learn(dry)
    assert dry.beam_break(10)
    assert dry.beam_break(RATE - 3.5)
    assert not dry.beam_break(RATE - 3)


def test_a_dip_while_opening_or_at_rest_is_not_a_beam_break(dry: Door) -> None:
    dry.close_limit(True)
    learn(dry)
    assert not dry.beam_break(10)
    dry.close_limit(False)
    assert dry.state == "OPENING"
    assert not dry.beam_break(10)


def test_loop_jitter_is_not_a_beam_break(dry: Door) -> None:
    """obstruction_loop() normalizes each check to 50 ms, so a check that ran late (19 pulses in
    60 ms) still reads about the sensor's rate."""
    closing(dry)
    learn(dry)
    assert not dry.beam_break(RATE * 50 / 51)
    assert not dry.beam_break(19 * 50 / 60)


def test_the_rate_follows_a_slower_sensor_while_the_door_is_at_rest(dry: Door) -> None:
    """A replaced or realigned sensor that pulses slower must not read as a beam break on every
    close from then on: checks at rest feed the rate even when they are well below it."""
    dry.close_limit(True)
    learn(dry)
    learn(dry, rate=8)
    dry.close_limit(False).wait(10000).open_limit(True).open_limit(False)
    assert dry.state == "CLOSING"
    assert not dry.beam_break(8)
    assert dry.beam_break(4)


def test_beam_breaks_stay_out_of_the_rate(dry: Door) -> None:
    closing(dry)
    learn(dry)
    for _ in range(BLOCK):
        assert dry.beam_break(2)
    assert dry.beam_break(10)


def test_checks_too_sparse_to_read_clear_do_not_feed_the_rate(dry: Door) -> None:
    dry.close_limit(True)
    learn(dry)
    for _ in range(BLOCK):
        dry.beam_break(2, learn=False)
    dry.close_limit(False).open_limit(True).open_limit(False)
    assert dry.state == "CLOSING"
    assert dry.beam_break(10)
