"""Dry contact without an encoder: the door state comes from the open and close limit switches,
and every command is a 500 ms pulse on the single button output (tx), plus the discrete open or
close output when one is fitted. Records main's behaviour with the real DryContactDoor."""

from __future__ import annotations

from .door import Door, known_bug


def pulses(d: Door, mark: int = 0) -> list[str]:
    return [f"{e.t} {e.text}" for e in d.pins(mark)]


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


@known_bug(
    "Limit switches still read OPENING after a Stop mid-open, so an Open then is dropped"
)
def test_open_after_a_stop_mid_open_without_an_encoder_is_sent(dry: Door) -> None:
    """Limit switches report no stop, so the state still reads OPENING after a Stop mid-open:
    an Open then must still go out.
    """
    dry.close_limit(True)
    dry.close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).open().wait(5000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)


@known_bug(
    "A position request after a Stop on a limit-switch board sends a second STOP and drops the move"
)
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


@known_bug(
    "Limit switches report no stop, so main drops a Close sent while the door opens"
)
def test_close_while_opening_without_an_encoder_is_sent(dry: Door) -> None:
    """Limit switches report no stop, so the Close behind the STOP must not wait for one."""
    dry.close_limit(True).close_limit(False).wait(300)  # opening
    m = dry.mark()
    dry.close().wait(5000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)


@known_bug(
    "Main pulses a second STOP for a Close after a Stop mid-open, then drops the Close"
)
def test_close_after_a_stop_mid_open_without_an_encoder_is_sent(dry: Door) -> None:
    """The state still reads OPENING after the Stop: the Close must not pulse a second STOP."""
    dry.close_limit(True).close_limit(False).wait(300)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)


@known_bug(
    "Main pulses a second STOP while the state still reads CLOSING, restarting the door"
)
def test_second_stop_without_an_encoder_is_not_sent(dry: Door) -> None:
    """A second STOP pulse on a single-button opener starts the stopped door again."""
    dry.open_limit(True).open_limit(False).wait(300)  # closing
    m = dry.mark()
    dry.stop().wait(600).stop().wait(5000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)


@known_bug("Main drops a position request made while a limit-switch door moves")
def test_position_while_moving_without_an_encoder_moves(dry: Door) -> None:
    """A position request while the door moves stops it, then moves to the position."""
    # open and close outputs: a single button would reverse the door after the Stop
    dry.discrete_pins().durations(10, 10)
    dry.open_limit(True).open_limit(False).wait(300)  # closing
    m = dry.mark()
    dry.position(0.25).wait(25000)
    assert dry.actions(m) == ["STOP", "CLOSE", "STOP"], dry.trace(m)


@known_bug(
    "Limit switches never report a stop, so the door reads OPENING or CLOSING forever after a Stop"
)
def test_stop_mid_travel_without_an_encoder_settles_to_stopped(dry: Door) -> None:
    """Nothing reports the stop, so the door reads STOPPED once the STOP has settled (2 s)."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000)
    assert dry.state == "STOPPED", dry.trace(m)


@known_bug(
    "The door still reads OPENING long after a Stop mid-open, so an Open is ignored"
)
def test_open_after_a_settled_stop_mid_open_without_an_encoder_is_sent(
    dry: Door,
) -> None:
    """Long after a Stop mid-open the door no longer reads OPENING: an Open goes out."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(5000).open().wait(3000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)


@known_bug(
    "The door still reads moving after a Stop, so a second Stop pulses again and restarts it"
)
def test_second_stop_after_a_settled_stop_without_an_encoder_is_not_sent(
    dry: Door,
) -> None:
    """A second Stop pulse on a single-button opener starts the stopped door again."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(5000).stop().wait(3000)
    assert dry.actions(m) == ["STOP"], dry.trace(m)


@known_bug("Main pulses a second STOP for the queued Close instead of sending it")
def test_close_queued_behind_a_stop_without_an_encoder_can_be_stopped(
    dry: Door,
) -> None:
    """The queued Close starts the door moving again, so a Stop then is sent."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000).stop().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE", "STOP"], dry.trace(m)


@known_bug(
    "Main pulses a second STOP for the queued Close, and the Open after it is ignored"
)
def test_open_while_a_queued_close_runs_without_an_encoder_is_sent(dry: Door) -> None:
    """The queued Close reverses the door, which now reads CLOSING: an Open then goes out."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).close().wait(5000).open().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE", "OPEN"], dry.trace(m)


@known_bug(
    "A press while the door moves leaves it reading its old direction on boards without an encoder"
)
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


@known_bug(
    "A press while the door moves leaves it reading its old direction on boards without an encoder"
)
def test_toggle_while_opening_without_an_encoder_settles_to_stopped(dry: Door) -> None:
    """A Toggle mid-travel is the same single press as a Stop, and settles the same way."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.toggle().wait(3000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


@known_bug(
    "After a Stop on a limit-switch board, a one-button Open is recorded going up, but the opener reverses"
)
def test_open_after_a_settled_stop_mid_open_with_one_button_reads_closing(
    dry: Door,
) -> None:
    """With one button, the Open is a press, and a stopped opener reverses its last move."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(1000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


@known_bug(
    "Limit switches still read OPENING after a Stop mid-open, so an Open then is dropped"
)
def test_open_after_a_settled_stop_mid_open_with_an_open_output_reads_opening(
    dry: Door,
) -> None:
    """A fitted open output drives the door open, whatever the last move was."""
    dry.discrete_pins().close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(3000).open().wait(1000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


@known_bug(
    "A Toggle while a Stop settles on a limit-switch board is not recorded as the reverse"
)
def test_toggle_while_a_stop_settles_without_an_encoder_reads_the_reverse(
    dry: Door,
) -> None:
    """The STOP pulse has gone out, so the Toggle is a press on a stopped door: it reverses."""
    dry.close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.stop().wait(600).toggle().wait(3000)
    assert dry.actions(m) == ["STOP", "TOGGLE"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


@known_bug(
    "A Close queued behind a Stop on a limit-switch board never pulses the close output"
)
def test_close_queued_behind_a_stop_pulses_the_close_output(dry: Door) -> None:
    """A fitted close output gets its pulse when the Close waits behind a STOP."""
    dry.discrete_pins().close_limit(True).close_limit(False).wait(3000)  # opening
    m = dry.mark()
    dry.close().wait(3000)
    assert "close 1" in [p.split(" ", 1)[1] for p in pulses(dry, m)], dry.trace(m)


@known_bug(
    "A position move after a Stop on a one-button limit-switch board goes out the wrong way"
)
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


@known_bug(
    "A position request after a Stop on a limit-switch board sends a second STOP and drops the move"
)
def test_position_after_a_stop_with_an_open_output_is_sent(dry: Door) -> None:
    """With a fitted open output the move up goes out as OPEN and is timed."""
    dry.discrete_pins().durations(10, 10).close_limit(True).close_limit(False).wait(
        3000
    )
    m = dry.mark()
    dry.stop().wait(3000).position(0.8).wait(10000)
    assert dry.actions(m) == ["STOP", "OPEN", "STOP"], dry.trace(m)


@known_bug(
    "A position request after a Stop on a limit-switch board sends a second STOP and drops the move"
)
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


@known_bug(
    "An Open while a limit-switch door closes leaves it reading CLOSING, even with an open output"
)
def test_open_while_closing_with_an_open_output_reads_opening(dry: Door) -> None:
    """A fitted open output drives the closing door open: it reads OPENING, so a Stop goes out."""
    dry.discrete_pins().durations(10, 10).open_limit(True).open_limit(False).wait(3000)
    m = dry.mark()
    dry.open().wait(3000)
    assert dry.state == "OPENING", dry.trace(m)
    dry.stop().wait(1000)
    assert dry.actions(m) == ["OPEN", "STOP"], dry.trace(m)


@known_bug(
    "an encoder board closes with TOGGLE without an obstruction sensor, so the close output never pulses"
)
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
