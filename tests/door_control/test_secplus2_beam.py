"""Security+ 2.0: the obstruction state from the opener's own reports, without a beam sensor wired
to ratgdo. Packets and times are from logs of real openers."""

from __future__ import annotations

import pytest

from .door import BEAM_STATUS_LAG_MS, Door, known_bug

BROKEN = 0x08
STILL_BROKEN = 0x01
BROKEN_AGAIN = 0x09
CLEAR = 0x00
UNDECODED = 0x04
RESTARTED = 0x20  # OBST_1 byte1 between an opener's restart and the next full close


def test_a_short_break_shows(sp2: Door) -> None:
    """The STATUS packets around a break under about 2 s say clear throughout."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(400).sp2_status("OPEN").wait(600)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)
    sp2.beam(CLEAR).wait(150).sp2_status("OPEN")
    assert sp2.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp2.trace(m)


def test_repeated_reports_of_the_beam_are_logged_once(sp2: Door) -> None:
    """While the beam stays broken the opener reports it again, also in the door status."""
    m = sp2.mark()
    sp2.beam(BROKEN).wait(180).beam(STILL_BROKEN).wait(170)
    sp2.sp2_status("OPEN", obstructed=True).wait(4000)
    sp2.beam(CLEAR).wait(250).sp2_status("OPEN")
    assert sp2.log_texts("Obstruction state=", m) == [
        "D Obstruction state=OBSTRUCTED",
        "D Obstruction state=CLEAR",
    ], sp2.trace(m)


def test_a_steady_block_shows_until_it_clears(sp2: Door) -> None:
    """STATUS follows a steady block 4.4 s late; the state must not go back to clear before it."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(416).sp2_status("OPEN").wait(3974)
    sp2.sp2_status("OPEN", obstructed=True).wait(47000)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)
    sp2.beam(CLEAR).wait(183).sp2_status("OPEN")
    assert sp2.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp2.trace(m)


def test_a_real_15_s_block(sp2: Door) -> None:
    """Every packet of one real opener: each broken report restarts the wait, so ratgdo never asks."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(180).sp2_status("OPEN").wait(4050)
    sp2.beam(STILL_BROKEN).wait(170).sp2_status("OPEN", obstructed=True).wait(8280)
    sp2.beam(BROKEN_AGAIN).wait(50).sp2_status("OPEN", obstructed=True).wait(4160)
    assert set(sp2.obstructions(m)) == {"OBSTRUCTED"}, sp2.trace(m)
    sp2.beam(CLEAR).wait(250).sp2_status("OPEN")
    assert sp2.obstructions(m)[-1] == "CLEAR", sp2.trace(m)
    assert sp2.since(m, "tx") == [], sp2.trace(m)


def test_a_block_whose_first_report_was_lost_shows(sp2: Door) -> None:
    sp2.beam(BROKEN).wait(1000).beam(CLEAR).wait(60000)
    sp2.sp2_status("OPEN").wait(4050).beam(STILL_BROKEN)
    assert sp2.obstruction == "OBSTRUCTED", sp2.trace()


def test_a_lost_clear_report_is_asked_about(sp2: Door) -> None:
    """The opener sends each OBST_1 once, so ratgdo asks when a break has not cleared."""
    sp2.sp2_status("OPEN").beam(BROKEN).wait(1000).sp2_status("OPEN")
    m = sp2.mark()
    sp2.wait(BEAM_STATUS_LAG_MS)
    assert [e.text.split()[0] for e in sp2.since(m, "tx")] == ["GET_STATUS"], sp2.trace(
        m
    )
    assert sp2.obstruction == "OBSTRUCTED", sp2.trace()
    sp2.sp2_status("OPEN")
    assert sp2.obstruction == "CLEAR", sp2.trace()


def test_a_break_that_cleared_is_not_asked_about(sp2: Door) -> None:
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(1000).beam(CLEAR).wait(2 * BEAM_STATUS_LAG_MS)
    assert sp2.since(m, "tx") == [], sp2.trace(m)


def test_another_break_starts_the_wait_again(sp2: Door) -> None:
    sp2.sp2_status("OPEN").beam(BROKEN).wait(BEAM_STATUS_LAG_MS - 1000)
    m = sp2.mark()
    sp2.beam(BROKEN).wait(BEAM_STATUS_LAG_MS - 1).sp2_status("OPEN")
    assert sp2.since(m, "tx") == [], sp2.trace(m)
    assert sp2.obstruction == "OBSTRUCTED", sp2.trace()


def test_an_opener_restart_shows_no_obstruction(sp2: Door) -> None:
    """After a power cut STATUS says obstructed until the next full close, with nothing there."""
    sp2.beam(BROKEN).wait(1000).beam(CLEAR)
    m = sp2.mark()
    sp2.sp2_status("STOPPED", obstructed=True)
    assert sp2.obstructions(m) == [], sp2.trace(m)
    assert sp2.obstruction == "CLEAR"


def test_a_break_ends_a_false_obstruction(sp2: Door) -> None:
    """ratgdo restarted with the opener, so STATUS is all it has until the beam breaks once."""
    sp2.sp2_status("STOPPED", obstructed=True)
    assert sp2.obstruction == "OBSTRUCTED"
    sp2.beam(BROKEN, RESTARTED).wait(1000).beam(CLEAR, RESTARTED)
    sp2.sp2_status("STOPPED", obstructed=True)
    assert sp2.obstruction == "CLEAR", sp2.trace()


def test_a_beam_blocked_since_before_the_start_clears(sp2: Door) -> None:
    sp2.sp2_status("OPEN", obstructed=True)
    assert sp2.obstruction == "OBSTRUCTED"
    sp2.beam(CLEAR).wait(183).sp2_status("OPEN")
    assert sp2.obstruction == "CLEAR", sp2.trace()


def test_an_opener_that_never_says_broken_keeps_the_status_bit(sp2: Door) -> None:
    """konnected-io/gdolib#28: OBST_1 is all zero as the beam breaks and as it clears."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(CLEAR).wait(416).sp2_status("OPEN").wait(3974)
    sp2.sp2_status("OPEN", obstructed=True).wait(47000)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)
    sp2.beam(CLEAR).wait(183).sp2_status("OPEN")
    assert sp2.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp2.trace(m)


@pytest.mark.parametrize("value", [CLEAR, UNDECODED])
@pytest.mark.parametrize(
    ("obstructed", "shown"),
    [
        pytest.param(False, "CLEAR", id="clear"),
        pytest.param(True, "OBSTRUCTED", id="obstructed"),
    ],
)
def test_the_status_bit_counts_until_a_break_was_reported(
    sp2: Door, value: int, obstructed: bool, shown: str
) -> None:
    m = sp2.mark()
    sp2.beam(value)
    assert sp2.obstructions(m) == [], sp2.trace(m)
    sp2.sp2_status("OPEN", obstructed=obstructed)
    assert sp2.obstruction == shown, sp2.trace(m)


def test_a_value_not_known_after_a_break_changes_nothing(sp2: Door) -> None:
    sp2.beam(BROKEN)
    m = sp2.mark()
    sp2.beam(UNDECODED).sp2_status("OPEN")
    assert sp2.obstructions(m) == [], sp2.trace(m)
    assert sp2.obstruction == "OBSTRUCTED"


def test_a_wired_beam_sensor_goes_first(sp2: Door) -> None:
    sp2.pin(False)
    m = sp2.mark()
    sp2.beam(BROKEN)
    assert sp2.obstructions(m) == [], sp2.trace(m)


def test_a_steady_line_soon_after_the_sensor_woke_is_no_beam_break(sp2: Door) -> None:
    """No pulses with the line high reads blocked only once the sensor had time to start pulsing."""
    sp2.obstruction_checks(700, 0, line_high=True, awake=False)
    assert sp2.obstructions() == [], sp2.trace()
    sp2.obstruction_checks(50, 0, line_high=True)
    assert sp2.obstructions() == ["OBSTRUCTED"], sp2.trace()


def test_status_obstruction_shows_before_the_pin_reads(sp2: Door) -> None:
    """Without a reading from the beam pin, the STATUS bit is the only obstruction source."""
    m = sp2.mark()
    sp2.sp2_status("CLOSED", obstructed=True)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)


@known_bug("The STATUS bit shows an obstruction while the beam sensor sleeps")
def test_status_obstruction_is_ignored_once_the_pin_reads_asleep(sp2: Door) -> None:
    """Some openers power the sensors down while the door is closed, and some say obstructed in
    every STATUS. If ratgdo restarts then, no pulses correct that until the door moves."""
    sp2.obstruction_pin_checks(102)
    m = sp2.mark()
    sp2.sp2_status("CLOSED", obstructed=True)
    assert sp2.obstructions(m) == [], sp2.trace(m)


def test_status_clear_still_shows_once_the_pin_reads_asleep(sp2: Door) -> None:
    sp2.sp2_status("CLOSED", obstructed=True)
    m = sp2.mark()
    sp2.obstruction_pin_checks(102).sp2_status("CLOSED")
    assert sp2.obstructions(m) == ["CLEAR"], sp2.trace(m)


def test_status_obstruction_shows_without_an_obstruction_pin(sp2: Door) -> None:
    """With input_obst_pin: none the line is always low, like a sleeping sensor, but only the
    opener reports obstructions."""
    sp2.obstruction_pin_checks(102, wired=False)
    m = sp2.mark()
    sp2.sp2_status("CLOSED", obstructed=True).wait(1000).sp2_status("CLOSED")
    assert sp2.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp2.trace(m)


def test_beam_report_shows_once_the_pin_reads_asleep(sp2: Door) -> None:
    sp2.obstruction_pin_checks(102).sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(1000)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)


def test_asleep_pin_does_not_detect_the_sensor_for_close(sp2: Door) -> None:
    """An unwired input can also read asleep, so Close stays a TOGGLE until the pin sees pulses."""
    sp2.obstruction_pin_checks(102).received("OPEN")
    sp2.close()
    assert sp2.actions() == ["TOGGLE"]
