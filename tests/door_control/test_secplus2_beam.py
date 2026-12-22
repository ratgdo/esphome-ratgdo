"""Security+ 2.0: the obstruction state from the opener's own reports, without a beam sensor wired
to ratgdo. Packets and times are from logs of real openers."""

from __future__ import annotations

import pytest

from .door import Door

BROKEN = 0x08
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


def test_a_steady_block_shows_until_it_clears(sp2: Door) -> None:
    """STATUS follows a steady block 4.4 s late; the state must not go back to clear before it."""
    sp2.sp2_status("OPEN")
    m = sp2.mark()
    sp2.beam(BROKEN).wait(416).sp2_status("OPEN").wait(3974)
    sp2.sp2_status("OPEN", obstructed=True).wait(47000)
    assert sp2.obstructions(m) == ["OBSTRUCTED"], sp2.trace(m)
    sp2.beam(CLEAR).wait(183).sp2_status("OPEN")
    assert sp2.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp2.trace(m)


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
    sp2.beam(CLEAR)
    assert sp2.obstruction == "CLEAR", sp2.trace()


@pytest.mark.parametrize("obstructed", [False, True])
def test_a_value_not_known_leaves_the_status_bit_in_use(
    sp2: Door, obstructed: bool
) -> None:
    m = sp2.mark()
    sp2.beam(UNDECODED)
    assert sp2.obstructions(m) == [], sp2.trace(m)
    sp2.sp2_status("OPEN", obstructed=obstructed)
    assert sp2.obstruction == ("OBSTRUCTED" if obstructed else "CLEAR"), sp2.trace(m)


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
