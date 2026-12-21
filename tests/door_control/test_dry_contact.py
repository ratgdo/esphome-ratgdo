"""Dry contact without an encoder: the door state comes from the open and close limit switches,
and every command is a 500 ms pulse on the single button output (tx), plus the discrete open or
close output when one is fitted. Records main's behaviour with the real DryContactDoor."""

from __future__ import annotations

import pytest

from .door import (
    CLOSE_PLAN_SETTLE_MS,
    PRESS_MS,
    PRESS_RELEASE_MS,
    WRONG_WAY_MAX_MS,
    Door,
    known_bug,
    opener_presses,
)


def pulses(d: Door, mark: int = 0) -> list[str]:
    return [f"{e.t} {e.text}" for e in d.pins(mark)]


def press(t: int) -> list[str]:
    """One press of the single button output at t, as pulses() lists it."""
    return [f"{t} tx 1", f"{t + PRESS_MS} tx 0"]


# When a command that runs again after a reversing press goes out: the press, then the gap
RERUN_MS = PRESS_MS + PRESS_RELEASE_MS


def test_limit_switches_set_the_end_states(dry: Door) -> None:
    dry.close_limit(True)
    assert dry.state == "CLOSED"
    m = dry.mark()
    dry.close_limit(False).wait(10000).open_limit(True)
    assert dry.states(m) == ["OPENING", "OPEN"]
    dry.open_limit(False)
    assert dry.state == "CLOSING"


def test_leaving_an_end_sets_the_direction(dry: Door) -> None:
    dry.open_limit(True)
    m = dry.mark()
    dry.open_limit(False)
    assert dry.states(m) == ["CLOSING"]


def test_open_is_a_500ms_button_pulse(dry: Door) -> None:
    dry.close_limit(True)
    m = dry.mark()
    dry.open().wait(1000)
    assert pulses(dry, m) == ["1000 tx 1", "1500 tx 0"]
    assert dry.actions(m) == ["OPEN"]


def test_open_at_the_open_limit_is_skipped(dry: Door) -> None:
    dry.open_limit(True)
    m = dry.mark()
    dry.open().wait(1000)
    assert pulses(dry, m) == []
    assert dry.logs("The door is already fully open", m)


def test_close_without_obstruction_sensor_pulses_as_toggle(dry: Door) -> None:
    dry.open_limit(True)
    m = dry.mark()
    dry.close().wait(1000)
    assert dry.actions(m) == ["TOGGLE"]
    assert pulses(dry, m) == ["1000 tx 1", "1500 tx 0"]


def test_close_at_the_close_limit_is_skipped(dry: Door) -> None:
    dry.obstruction_sensor().close_limit(True)
    m = dry.mark()
    dry.close().wait(1000)
    assert pulses(dry, m) == []
    assert dry.logs("The door is already fully closed", m)


def test_stop_mid_travel_is_one_pulse(dry: Door) -> None:
    """A Stop between the limits is one 500 ms button pulse."""
    dry.close_limit(True).open().wait(1000).close_limit(False).wait(2000)
    m = dry.mark()
    dry.stop().wait(1000)
    assert pulses(dry, m) == [f"{4000} tx 1", f"{4500} tx 0"]


def test_discrete_outputs_pulse_with_the_button(dry: Door) -> None:
    dry.discrete_pins().close_limit(True)
    m = dry.mark()
    dry.open().wait(1000)
    assert pulses(dry, m) == ["1000 open 1", "1000 tx 1", "1500 open 0", "1500 tx 0"]
    m = dry.mark()
    dry.close_limit(False).wait(10000).open_limit(
        True
    ).obstruction_sensor().close().wait(1000)
    assert [p.split(" ", 1)[1] for p in pulses(dry, m)] == [
        "close 1",
        "tx 1",
        "close 0",
        "tx 0",
    ]


def test_encoder_build_skips_by_the_reported_state(dc: Door) -> None:
    """Encoder builds have no limit switches, so the skip uses the encoder's door state."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.open().wait(1000)
    assert pulses(dc, m) == []
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(1000)
    assert [p.split(" ", 1)[1] for p in pulses(dc, m)] == ["tx 1", "tx 0"]


def test_open_after_a_stop_mid_close_without_an_encoder_is_sent(dry: Door) -> None:
    """Limit switches report no stop mid-travel: an Open after a Stop must still go out."""
    dry.open_limit(True)
    dry.open_limit(False).wait(3000)  # closing
    m = dry.mark()
    dry.stop().wait(600).open().wait(5000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)


def test_open_after_a_stop_mid_open_without_an_encoder_is_sent(dry: Door) -> None:
    """Limit switches report no stop, so the state still reads OPENING after a Stop mid-open:
    an Open then must still go out.
    """
    dry.close_limit(True)
    dry.close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).open().wait(5000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)


def test_position_after_a_stop_without_an_encoder_moves_once(dry: Door) -> None:
    """The state still reads CLOSING after a Stop: the queued move must not stop the door again
    and again, only move once and stop at the position.
    """
    # open and close outputs: a single button would reverse the door after the Stop
    dry.discrete_pins().durations(10, 10)
    dry.open_limit(True)
    dry.open_limit(False).wait(3000)  # closing
    m = dry.mark()
    dry.stop().wait(600).position(0.2).wait(20000)
    assert dry.actions(m) == ["STOP", "CLOSE", "STOP"], dry.trace(m)


def test_stop_without_an_encoder_settles_without_a_warning(dry: Door) -> None:
    """Limit switches never report a stop mid-travel; that is normal, not a fault."""
    dry.open_limit(True)
    dry.open_limit(False).wait(3000)  # closing
    m = dry.mark()
    dry.stop().wait(5000)
    assert not [e for e in dry.since(m, "log") if e.text.startswith("W ")], dry.trace(m)


def test_close_while_opening_without_an_encoder_is_sent(dry: Door) -> None:
    """Limit switches report no stop, so the Close behind the STOP must not wait for one."""
    dry.close_limit(True).close_limit(False).wait(300)  # opening
    m = dry.mark()
    dry.close().wait(5000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)


def test_close_after_a_stop_mid_open_without_an_encoder_is_sent(dry: Door) -> None:
    """The state still reads OPENING after the Stop: the Close must not pulse a second STOP."""
    dry.close_limit(True).close_limit(False).wait(300)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)


def test_second_stop_without_an_encoder_is_not_sent(dry: Door) -> None:
    """A second STOP pulse on a single-button opener starts the stopped door again."""
    dry.open_limit(True).open_limit(False).wait(300)  # closing
    m = dry.mark()
    dry.stop().wait(600).stop().wait(5000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)


def test_position_while_moving_without_an_encoder_moves(dry: Door) -> None:
    """A position request while the door moves stops it, then moves to the position."""
    # open and close outputs: a single button would reverse the door after the Stop
    dry.discrete_pins().durations(10, 10)
    dry.open_limit(True).open_limit(False).wait(300)  # closing
    m = dry.mark()
    dry.position(0.25).wait(25000)
    assert dry.actions(m) == ["STOP", "CLOSE", "STOP"], dry.trace(m)


def test_position_after_a_stop_without_an_encoder_runs_from_where_it_stopped(
    dry: Door,
) -> None:
    """The estimate stops with the door: a move queued behind the Stop is timed from where the
    door stopped, not from where the estimate drifted while the STOP settled.
    """
    # open and close outputs: a single button would reverse the door after the Stop
    dry.discrete_pins().durations(10, 10)
    dry.open_limit(True).open_limit(False).wait(3000)  # closing from open, about 70 %
    m = dry.mark()
    dry.stop().wait(600).position(0.2).wait(10000)
    acts = dry.since(m, "action")
    assert [e.text for e in acts] == ["STOP", "CLOSE", "STOP"], dry.trace(m)
    assert 4800 <= acts[2].t - acts[1].t <= 5200, dry.trace(m)  # 50 % of 10 s
    assert abs(dry.door_position - 0.2) < 0.03, dry.trace(m)


def test_close_after_a_stop_with_a_closing_delay_tracks_from_the_pulse(
    dry_delay: Door,
) -> None:
    """The closing delay holds the queued close back: the estimate starts with the pulse, not
    while the door still waits.
    """
    dry_delay.durations(10, 10).closing_delay(3)
    dry_delay.close_limit(True).close_limit(False).wait(
        5000
    )  # opening from closed, about 50 %
    m = dry_delay.mark()
    # the Close's 2 s expiry, then the 3 s closing delay, then 100 ms
    dry_delay.stop().wait(600).close().wait(5100)
    acts = dry_delay.since(m, "action")
    assert [e.text for e in acts] == ["STOP", "TOGGLE"], dry_delay.trace(m)
    stopped_at = dry_delay.door_position
    assert 0.45 <= stopped_at <= 0.55, dry_delay.trace(
        m
    )  # not moved while the close waited
    dry_delay.wait(2000)
    assert abs(stopped_at - dry_delay.door_position - 0.2) < 0.03, dry_delay.trace(m)


def test_stop_mid_travel_without_an_encoder_settles_to_stopped(dry: Door) -> None:
    """Nothing reports the stop, so the door reads STOPPED once the STOP has settled (2 s)."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000)
    assert dry.state == "STOPPED", dry.trace(m)


def test_second_stop_after_a_settled_stop_without_an_encoder_is_not_sent(
    dry: Door,
) -> None:
    """A second Stop pulse on a single-button opener starts the stopped door again."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(5000).stop().wait(3000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)


def test_close_queued_behind_a_stop_without_an_encoder_can_be_stopped(
    dry: Door,
) -> None:
    """The queued Close starts the door moving again, so a Stop then is sent."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000).stop().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE", "STOP"], dry.trace(m)


def test_open_while_a_queued_close_runs_without_an_encoder_is_sent(dry: Door) -> None:
    """The queued Close reverses the door, which now reads CLOSING: an Open then goes out."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000).open().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE", "OPEN"], dry.trace(m)


def test_open_while_closing_without_an_encoder_settles_to_stopped(dry: Door) -> None:
    """The Open is one press, which stops some openers and reverses others; nothing reports
    which. Like a Stop, the door reads STOPPED once it has settled, where the press caught it.
    """
    # closing, near 70 % (10 s travel, 3 s in)
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(3000)
    m = dry.mark()
    dry.open().wait(3000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)
    assert abs(dry.door_position - 0.7) < 0.05, dry.trace(m)


def test_open_while_closing_is_one_press_until_the_opener_is_configured(
    dry: Door,
) -> None:
    """A press while closing stops some openers and reverses others: with Stop reverses while
    closing off the Open is one press, not a planned stop and second press.
    """
    dry.open_limit(True).open_limit(False).wait(3000)  # closing
    m = dry.mark()
    dry.open().wait(5000)
    assert pulses(dry, m) == ["4000 tx 1", "4500 tx 0"], dry.trace(m)


def test_toggle_while_opening_without_an_encoder_settles_to_stopped(dry: Door) -> None:
    """A Toggle mid-travel is the same single press as a Stop, and settles the same way."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.toggle().wait(3000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_open_after_a_settled_stop_mid_open_with_one_button_reads_closing(
    dry: Door,
) -> None:
    """With one button, the Open is a press, and a stopped opener reverses its last move."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(1000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_open_after_a_settled_stop_mid_open_is_one_press_until_the_opener_is_configured(
    dry: Door,
) -> None:
    """The planned presses would include one while closing, which stops some openers and
    reverses others: with Stop reverses while closing off the Open is one press, and says so.
    """
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    dry.stop().wait(3000)
    m = dry.mark()
    dry.open().wait(5000)
    assert pulses(dry, m) == ["7000 tx 1", "7500 tx 0"], dry.trace(m)
    assert [e for e in dry.since(m, "log") if e.text.startswith("W ")], dry.trace(m)


def test_open_after_a_settled_stop_mid_open_with_an_open_output_reads_opening(
    dry: Door,
) -> None:
    """A fitted open output drives the door open, whatever the last move was."""
    dry.discrete_pins().close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(1000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_toggle_while_a_stop_settles_without_an_encoder_reads_the_reverse(
    dry: Door,
) -> None:
    """The STOP pulse has gone out, so the Toggle is a press on a stopped door: it reverses."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).toggle().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_close_queued_behind_a_stop_pulses_the_close_output(dry: Door) -> None:
    """A fitted close output gets its pulse when the Close waits behind a STOP."""
    dry.discrete_pins().close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.close().wait(3000)
    assert "close 1" in [p.split(" ", 1)[1] for p in pulses(dry, m)], dry.trace(m)


def test_position_the_press_would_move_away_from_is_not_sent(dry: Door) -> None:
    """After a Stop mid-open, one press closes the door: a move up cannot be timed, so it is
    not sent.
    """
    dry.durations(10, 10).close_limit(True).close_limit(False).wait(
        3000
    )  # opening, near 30 %
    m = dry.mark()
    dry.stop().wait(3000).position(0.8).wait(10000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_position_after_a_stop_with_an_open_output_is_sent(dry: Door) -> None:
    """With a fitted open output the move up goes out as OPEN and is timed."""
    dry.discrete_pins().durations(10, 10).close_limit(True).close_limit(False).wait(
        3000
    )
    m = dry.mark()
    dry.stop().wait(3000).position(0.8).wait(10000)
    assert dry.actions(m) == ["STOP", "OPEN", "STOP"], dry.trace(m)


def test_position_the_press_would_move_toward_is_sent(dry: Door) -> None:
    """After a Stop mid-open, one press closes the door: a move down is timed from the press."""
    dry.durations(10, 10).close_limit(True).close_limit(False).wait(
        3000
    )  # opening, near 30 %
    m = dry.mark()
    dry.stop().wait(3000).position(0.1).wait(5000)
    acts = dry.since(m, "action")
    assert [e.text for e in acts] == ["STOP", "CLOSE", "STOP"], dry.trace(m)
    assert 1800 <= acts[2].t - acts[1].t <= 2200, dry.trace(m)  # 20 % of 10 s
    assert dry.state == "STOPPED", dry.trace(m)


def test_open_while_closing_with_an_open_output_reads_opening(dry: Door) -> None:
    """A fitted open output drives the closing door open: it reads OPENING, so a Stop goes out."""
    dry.discrete_pins().durations(10, 10).open_limit(True).open_limit(False).wait(3000)
    m = dry.mark()
    dry.open().wait(3000)
    assert dry.state == "OPENING", dry.trace(m)
    dry.stop().wait(1000)
    assert dry.actions(m) == ["OPEN", "STOP"], dry.trace(m)


# The closing delay the dry_delay tests set
CLOSING_DELAY_S = 3
# main's warning that one press sends the door the other way
ONE_PRESS_WARNING = "One button press reverses the stopped door's last move"


def stopped_mid_close(d: Door) -> Door:
    """Closing from the open limit for 3 s, then stopped and settled to STOPPED."""
    return d.open_limit(True).open_limit(False).wait(3000).stop().wait(3000)


def test_close_after_a_settled_stop_mid_close_with_one_button_closes(dry: Door) -> None:
    """One press at a door stopped mid-close sends it up: the Close presses at once, stops the
    door soon after, then presses again, and the door ends closing.
    """
    stopped_mid_close(dry)
    m = dry.mark()
    start = dry.now
    dry.close().wait(CLOSE_PLAN_SETTLE_MS)
    sent = opener_presses(dry, m)
    assert len(sent) == 3, dry.trace(m)
    assert sent[0] == start, dry.trace(m)
    assert sent[1] - sent[0] <= WRONG_WAY_MAX_MS, dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)
    assert not dry.logs(ONE_PRESS_WARNING, m), dry.trace(m)


def test_close_after_a_settled_stop_mid_close_with_one_button_closes_timeline(
    dry: Door,
) -> None:
    """After a Stop mid-close one press reverses the door: the Close stops it, then presses
    again.
    """
    dry.open_limit(True).open_limit(False).wait(3000)  # closing
    m = dry.mark()
    dry.stop().wait(3000).close().wait(5000)
    assert dry.actions(m) == ["STOP", "TOGGLE", "STOP", "TOGGLE"], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "OPENING", "STOPPED", "CLOSING"], dry.trace(m)
    assert not [e for e in dry.since(m, "log") if e.text.startswith("W ")], dry.trace(m)


def test_close_while_an_open_waits_to_run_again_replaces_it(dry: Door) -> None:
    """The Open's first press sends the door down; a Close before the Open runs again keeps the
    door closing and drops the Open.
    """
    dry.stop_reverses_while_closing().close_limit(True).close_limit(False).wait(
        3000
    )  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(300).close().wait(5000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_close_after_a_settled_stop_mid_close_holds_back_only_the_closing_press(
    dry_delay: Door,
) -> None:
    """The closing delay holds back the press that closes the door, not the one that sends it up
    first, nor the stop after it.
    """
    stopped_mid_close(dry_delay.closing_delay(CLOSING_DELAY_S))
    m = dry_delay.mark()
    start = dry_delay.now
    dry_delay.close().wait(CLOSE_PLAN_SETTLE_MS)
    sent = opener_presses(dry_delay, m)
    assert len(sent) == 3, dry_delay.trace(m)
    assert sent[0] == start, dry_delay.trace(m)
    assert sent[1] - sent[0] <= WRONG_WAY_MAX_MS, dry_delay.trace(m)
    assert sent[2] - start >= CLOSING_DELAY_S * 1000, dry_delay.trace(m)
    assert dry_delay.state == "CLOSING", dry_delay.trace(m)


def test_close_after_a_settled_stop_mid_close_holds_back_only_the_closing_press_timeline(
    dry_delay: Door,
) -> None:
    """The closing delay holds back the press that closes the door, not the one that sends it up
    first.
    """
    dry_delay.closing_delay(3).open_limit(True).open_limit(False).wait(5000)  # closing
    m = dry_delay.mark()
    dry_delay.stop().wait(3000).close().wait(9000)
    assert dry_delay.actions(m) == ["STOP", "TOGGLE", "STOP", "TOGGLE"], (
        dry_delay.trace(m)
    )
    assert pulses(dry_delay, m) == [
        *press(6000),
        *press(9000),
        *press(9000 + RERUN_MS),
        # the Stop's 2 s settle, then the 3 s closing delay
        *press(9000 + RERUN_MS + 5000),
    ], dry_delay.trace(m)


def test_close_after_a_held_toggle_replaces_it(dry_delay: Door) -> None:
    """A Toggle the closing delay still holds back, then a Close a second later: the Close replaces
    the Toggle, which never goes out, and makes its own presses. Up and stop at once, the closing
    press once the delay allows.
    """
    stopped_mid_close(dry_delay.closing_delay(CLOSING_DELAY_S))
    m = dry_delay.mark()
    dry_delay.toggle().wait(1000)
    start = dry_delay.now
    dry_delay.close().wait(CLOSE_PLAN_SETTLE_MS)
    sent = opener_presses(dry_delay, m)
    assert len(sent) == 3, dry_delay.trace(m)
    assert sent[0] == start, dry_delay.trace(m)
    assert sent[1] - sent[0] <= WRONG_WAY_MAX_MS, dry_delay.trace(m)
    assert sent[2] - start >= CLOSING_DELAY_S * 1000, dry_delay.trace(m)
    assert dry_delay.state == "CLOSING", dry_delay.trace(m)


def test_close_after_a_held_toggle_replaces_it_timeline(dry_delay: Door) -> None:
    """A Close whose first press reverses the door's last move replaces a press the closing delay
    still holds back, as a press through door_action would: the held Toggle never goes out.
    """
    dry_delay.closing_delay(3)
    dry_delay.open_limit(True).open_limit(False).wait(3000)  # closing
    dry_delay.stop().wait(3000)  # stopped mid-close
    m = dry_delay.mark()
    dry_delay.toggle().wait(1000).close().wait(10000)
    assert dry_delay.actions(m) == ["TOGGLE", "STOP", "TOGGLE"], dry_delay.trace(m)
    assert dry_delay.states(m) == ["OPENING", "STOPPED", "CLOSING"], dry_delay.trace(m)
    assert pulses(dry_delay, m) == [
        *press(8000),
        *press(8000 + RERUN_MS),
        # the Stop's 2 s settle, then the 3 s closing delay
        *press(8000 + RERUN_MS + 5000),
    ], dry_delay.trace(m)


def test_close_with_discrete_outputs_pulses_the_close_output_with_an_encoder(
    dc: Door,
) -> None:
    """With the opener's Close input wired to the close output, a Close drives it, also on an
    encoder board without an obstruction sensor.
    """
    dc.discrete_pins().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(1000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert [p.split(" ", 1)[1] for p in pulses(dc, m)] == [
        "close 1",
        "tx 1",
        "close 0",
        "tx 0",
    ]


def test_open_between_the_limits_after_boot_is_sent(dry: Door) -> None:
    """#398: booted with neither limit switch on, the state is unknown, but Open still goes out."""
    assert dry.state == "UNKNOWN"
    m = dry.mark()
    dry.open().wait(1000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert [p.split(" ", 1)[1] for p in pulses(dry, m)] == ["tx 1", "tx 0"]


def test_close_between_the_limits_after_boot_is_sent(dry: Door) -> None:
    dry.obstruction_sensor()
    assert dry.state == "UNKNOWN"
    m = dry.mark()
    dry.close().wait(1000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert [p.split(" ", 1)[1] for p in pulses(dry, m)] == ["tx 1", "tx 0"]


def test_limit_switches_set_the_position(dry: Door) -> None:
    """#398: reaching a limit puts the cover at that end, whatever it estimated before."""
    dry.open_limit(True)
    assert dry.door_position == 1.0
    dry.open_limit(False).wait(5000).close_limit(True)
    assert dry.door_position == 0.0


def test_close_without_discrete_outputs_pulses_only_the_button(dry: Door) -> None:
    """#587: with no discrete close output fitted, CLOSE pulses the button and touches no null pin.
    A regression dereferences the null pin, so it shows up as a crash of the test run.
    """
    dry.obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(1000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert [p.split(" ", 1)[1] for p in pulses(dry, m)] == ["tx 1", "tx 0"]


def test_sync_after_a_stop_without_an_encoder_keeps_it_stopped(dry: Door) -> None:
    """A sync rereads both limit switches; with neither reached they say nothing new, so a door
    that stopped mid-travel stays STOPPED and a second Stop sends no pulse that would restart it.
    """
    dry.durations(10, 10).close_limit(True).wait(1000)
    dry.open().close_limit(False).wait(3000)
    dry.stop().wait(3000)
    assert dry.state == "STOPPED"
    m = dry.mark()
    dry.open_limit(False).close_limit(False)  # what sync() does
    assert dry.state == "STOPPED", dry.trace(m)
    dry.stop().wait(3000)
    assert dry.actions(m) == [], dry.trace(m)


@pytest.mark.parametrize(
    ("command", "action"), [("open", "OPEN"), ("toggle", "TOGGLE")]
)
def test_press_while_closing_reads_opening_when_stop_reverses_while_closing(
    dry: Door, command: str, action: str
) -> None:
    """With Stop reverses while closing on, a press while closing reverses the door: an Open or a
    Toggle is that one press, and the door reads OPENING, not a stop.
    """
    dry.stop_reverses_while_closing().open_limit(True).open_limit(False).wait(
        3000
    )  # closing
    m = dry.mark()
    getattr(dry, command)().wait(3000)
    assert dry.actions(m) == [action], dry.trace(m)
    assert dry.states(m) == ["OPENING"], dry.trace(m)


def test_open_after_a_settled_stop_mid_open_is_two_presses_when_stop_reverses_while_closing(
    dry: Door,
) -> None:
    """With Stop reverses while closing on, the press that sends the door down is followed by one
    that reverses it, released first.
    """
    dry.stop_reverses_while_closing().close_limit(True).close_limit(False).wait(
        3000
    )  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(4000)
    assert dry.actions(m) == ["STOP", "OPEN", "OPEN"], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "CLOSING", "OPENING"], dry.trace(m)
    assert pulses(dry, m) == [*press(4000), *press(7000), *press(7000 + RERUN_MS)], (
        dry.trace(m)
    )


def test_stop_while_closing_reads_opening_when_stop_reverses_while_closing(
    dry: Door,
) -> None:
    """With Stop reverses while closing on, the Stop is a press that reverses the closing door: it
    reads OPENING from where it turned, and an Open after it sends nothing.
    """
    dry.durations(10, 10).stop_reverses_while_closing()
    dry.open_limit(True).open_limit(False).wait(3000)  # closing, about 70 %
    m = dry.mark()
    dry.stop().wait(3000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)
    assert dry.states(m) == ["OPENING"], dry.trace(m)
    assert abs(dry.door_position - 1.0) < 0.03, dry.trace(m)  # 70 % plus 3 s up
    m = dry.mark()
    dry.open().wait(3000)
    assert dry.actions(m) == [], dry.trace(m)


def test_position_while_closing_is_dropped_when_stop_reverses_while_closing(
    dry: Door,
) -> None:
    """With Stop reverses while closing on, the Stop before the move reverses the door: it reads
    OPENING, and the move is dropped as one a press would send the other way.
    """
    dry.durations(10, 10).stop_reverses_while_closing()
    dry.open_limit(True).open_limit(False).wait(3000)  # closing, about 70 %
    m = dry.mark()
    dry.position(0.2).wait(5000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)
    assert dry.states(m) == ["OPENING"], dry.trace(m)
    assert dry.logs("not moving to position 0.20", m), dry.trace(m)


def test_position_stop_while_closing_reads_opening_when_stop_reverses_while_closing(
    dry: Door,
) -> None:
    """With Stop reverses while closing on, the Stop that ends a closing move reverses the door:
    it reads OPENING.
    """
    dry.durations(10, 10).stop_reverses_while_closing().open_limit(True)
    m = dry.mark()
    dry.position(0.5).open_limit(False).wait(6000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


def test_open_after_a_settled_stop_mid_open_is_not_held_back_by_the_closing_delay(
    dry_delay: Door,
) -> None:
    """The closing delay is door_action's, for a Close: with Stop reverses while closing on, an
    Open's presses go out as planned, each released before the next.
    """
    dry_delay.closing_delay(3).stop_reverses_while_closing()
    dry_delay.close_limit(True).close_limit(False).wait(3000)  # opening
    dry_delay.stop().wait(3000)
    m = dry_delay.mark()
    dry_delay.open().wait(5000)
    assert dry_delay.actions(m) == ["OPEN", "OPEN"], dry_delay.trace(m)
    assert pulses(dry_delay, m) == [*press(7000), *press(7000 + RERUN_MS)], (
        dry_delay.trace(m)
    )


def test_position_whose_stop_reverses_a_timed_move_calls_off_its_stop(
    dry: Door,
) -> None:
    """With Stop reverses while closing on, a new position request during a timed close sends a
    Stop that reverses the door; the first move's timer goes with it (the new state calls off the
    position callbacks), so no second Stop interrupts the reversed door when its deadline passes.
    """
    dry.durations(10, 10).stop_reverses_while_closing().open_limit(True)
    m = dry.mark()
    dry.position(0.2).open_limit(False).wait(
        2000
    )  # closing, the Stop for 0.2 due at 8 s
    dry.position(0.5).wait(10000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


@known_bug(
    "#840 the move's Stop goes out with the door back at the open limit, which starts it closing"
)
def test_position_from_open_that_never_leaves_the_open_limit_sends_no_stop(
    dry: Door,
) -> None:
    """#840: the beam is broken within half a second of the Close, and the opener reverses the door
    straight back. The open limit input is filtered for 500 ms, so it never reads released: the
    door is at rest at the open limit, and the move's Stop would start it closing.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.position(0.25).wait(12000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "OPEN", dry.trace(m)


def test_position_from_open_sends_its_stop_once_the_door_leaves(dry: Door) -> None:
    """The control for #840: a door that left the open limit is stopped at the position, 7.5 s
    after the Close on a 10 s close.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.position(0.25).wait(600).open_limit(False).wait(6800)  # 7.4 s after the Close
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    dry.wait(200)  # 7.6 s
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)


def test_position_from_open_that_returns_to_the_open_limit_sends_no_stop(
    dry: Door,
) -> None:
    """#840's other shape: the door leaves the open limit and reads it again before the move's
    deadline, after a slower beam break or a reverse from the wall button. Main already gets
    this right, since the return to OPEN calls off the move's Stop; this keeps a fix for #840
    from tracking only whether the door ever left.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.position(0.25).wait(600).open_limit(False).wait(1000).open_limit(True).wait(
        12000
    )
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "OPEN", dry.trace(m)
