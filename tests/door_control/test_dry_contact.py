"""Dry contact without an encoder: the door state comes from the open and close limit switches,
and every command is a 500 ms pulse on the single button output (tx), plus the discrete open or
close output when one is fitted. Records main's behaviour with the real DryContactDoor."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import (
    BEAM_SENSOR_OR_NONE,
    CLOSE_PLAN_SETTLE_MS,
    OBSTRUCTION_RATE,
    OBSTRUCTION_READ_MS,
    PRESS_MS,
    PRESS_RELEASE_MS,
    WRONG_WAY_MAX_MS,
    Door,
    flickers,
    known_bug,
    learn_obstruction_rate,
    opener_presses,
    set_up,
)


def pulses(d: Door, mark: int = 0) -> list[str]:
    return [f"{e.t} {e.text}" for e in d.pins(mark)]


def pulse_texts(d: Door, mark: int = 0) -> list[str]:
    """The output pin changes, without their times."""
    return [e.text for e in d.pins(mark)]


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


@pytest.mark.parametrize(
    ("switches", "states"),
    [
        pytest.param({"closed": True}, ["CLOSED"], id="closed"),
        pytest.param({"opened": True}, ["OPEN"], id="open"),
        pytest.param({}, [], id="between_the_limits"),
        # One is stuck
        pytest.param({"opened": True, "closed": True}, ["OPEN"], id="both"),
    ],
)
def test_the_sync_after_boot_reads_the_limit_switches(
    dry: Door, switches: dict[str, bool], states: list[str]
) -> None:
    dry.sync(**switches)
    assert dry.states() == states, dry.trace()


def test_a_limit_switch_on_since_boot_releases(dry: Door) -> None:
    dry.sync(closed=True).wait(1000).close_limit(False)
    assert dry.state == "OPENING", dry.trace()


def test_a_sync_with_an_encoder_reads_no_limit_switch(dc: Door) -> None:
    """The door was closed when it was last seen: the count says so, whatever a switch would."""
    dc.calibrated().sync(opened=True)
    assert dc.state == "CLOSED", dc.trace()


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
    assert dry.log_texts("No stop report", m) == [
        "D No stop report on this board; taking the door as stopped"
    ]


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
    assert dry.actions(m) == ["TOGGLE", "STOP", "TOGGLE"], dry.trace(m)
    assert dry.states(m) == ["OPENING", "STOPPED", "CLOSING"], dry.trace(m)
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
    assert dry_delay.actions(m) == ["TOGGLE", "STOP", "TOGGLE"], dry_delay.trace(m)
    assert dry_delay.states(m) == ["OPENING", "STOPPED", "CLOSING"], dry_delay.trace(m)
    assert pulses(dry_delay, m) == [
        *press(start),
        *press(start + RERUN_MS),
        # the Stop's 2 s settle, then the 3 s closing delay
        *press(start + RERUN_MS + 5000),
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
    assert dry_delay.actions(m) == ["TOGGLE", "STOP", "TOGGLE"], dry_delay.trace(m)
    assert dry_delay.states(m) == ["OPENING", "STOPPED", "CLOSING"], dry_delay.trace(m)
    assert pulses(dry_delay, m) == [
        *press(start),
        *press(start + RERUN_MS),
        # the Stop's 2 s settle, then the 3 s closing delay
        *press(start + RERUN_MS + 5000),
    ], dry_delay.trace(m)


def held_back(d: Door, command: Callable[[Door], Door] = Door.close) -> int:
    """A Close at the open limit with a 5 s closing delay, and then the door leaves the limit, closed
    from a remote. Returns the mark before the Close."""
    d.durations(12, 12).closing_delay(5).open_limit(True)
    m = d.mark()
    command(d).wait(1000).open_limit(False)
    return m


def to_half(d: Door) -> Door:
    return d.position(0.5)


def test_held_back_close_is_dropped_once_the_door_closed(dry_delay: Door) -> None:
    """A press would open the door again."""
    m = held_back(dry_delay)
    dry_delay.wait(2000).close_limit(True).wait(5000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


@BEAM_SENSOR_OR_NONE
def test_held_back_close_is_dropped_while_the_door_closes(
    dry_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """A press would stop the door partway."""
    m = held_back(fit(dry_delay))
    dry_delay.wait(12000).close_limit(True).wait(1000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_stop_still_works_after_a_held_back_close_was_dropped(dry_delay: Door) -> None:
    m = held_back(dry_delay)
    dry_delay.wait(6000).stop().wait(1000)
    assert dry_delay.actions(m) == ["STOP"], dry_delay.trace(m)


def test_held_back_move_down_is_dropped_while_the_door_closes(dry_delay: Door) -> None:
    """With the STOP it planned: the door goes on to the closed limit."""
    m = held_back(dry_delay, to_half)
    dry_delay.wait(12000).close_limit(True).wait(1000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_held_back_move_down_the_closed_door_dropped_leaves_no_stop(
    dry_delay: Door,
) -> None:
    held_back(dry_delay, to_half)
    dry_delay.wait(2000).close_limit(True).wait(5000)
    m = dry_delay.mark()
    dry_delay.open().wait(500).close_limit(False).wait(11000).open_limit(True)
    assert dry_delay.actions(m) == ["OPEN"], dry_delay.trace(m)


def test_held_back_close_goes_out_on_a_close_output_while_the_door_closes(
    dry_delay: Door,
) -> None:
    """That output can only close the door."""
    m = held_back(dry_delay.discrete_pins())
    dry_delay.wait(6000)
    assert dry_delay.actions(m) == ["CLOSE"], dry_delay.trace(m)
    assert dry_delay.state == "CLOSING", dry_delay.trace(m)


def test_held_back_move_down_is_dropped_on_a_close_output_while_the_door_closes(
    dry_delay: Door,
) -> None:
    """The output does no harm, but the move's STOP would come at the wrong place."""
    m = held_back(dry_delay.discrete_pins(), to_half)
    dry_delay.wait(12000).close_limit(True).wait(1000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_held_back_close_is_dropped_on_a_close_output_once_the_door_closed(
    dry_delay: Door,
) -> None:
    m = held_back(dry_delay.discrete_pins())
    dry_delay.wait(2000).close_limit(True).wait(5000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_close_goes_out_at_open_after_the_closing_delay(dry_delay: Door) -> None:
    dry_delay.closing_delay(5).open_limit(True)
    m = dry_delay.mark()
    dry_delay.close().wait(4999)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)
    dry_delay.wait(1)
    assert dry_delay.actions(m) == ["TOGGLE"], dry_delay.trace(m)


def test_close_goes_out_at_open_after_the_closing_delay_with_a_beam_sensor(
    dry_delay: Door,
) -> None:
    dry_delay.closing_delay(5).obstruction_sensor().open_limit(True)
    m = dry_delay.mark()
    dry_delay.close().wait(5000)
    assert dry_delay.actions(m) == ["CLOSE"], dry_delay.trace(m)


HELD_CLOSE_TO_AN_OPENED_DOOR = known_bug(
    "a Close held by the closing delay goes out although the door was opened meanwhile"
)


@HELD_CLOSE_TO_AN_OPENED_DOOR
def test_held_back_close_is_dropped_for_a_door_closed_and_opened_again(
    dry_delay: Door,
) -> None:
    """From a remote, within the delay: the one button would stop the door partway."""
    dry_delay.closing_delay(20).open_limit(True)
    m = dry_delay.mark()
    dry_delay.close().wait(500).open_limit(False).wait(6000).close_limit(True)
    dry_delay.wait(3000).close_limit(False).wait(15000)
    set_up(dry_delay, dry_delay.states(m)[:3] == ["CLOSING", "CLOSED", "OPENING"])
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


@HELD_CLOSE_TO_AN_OPENED_DOOR
def test_held_back_close_is_dropped_for_a_door_turned_back_open(
    dry_delay: Door,
) -> None:
    """It went down and up again without reaching CLOSED, so it never reads OPENING."""
    m = held_back(dry_delay)
    dry_delay.wait(1000).open_limit(True).wait(5000)
    set_up(dry_delay, dry_delay.states(m) == ["CLOSING", "OPEN"])
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


@HELD_CLOSE_TO_AN_OPENED_DOOR
def test_held_back_close_is_dropped_for_a_door_opened_from_partway(
    dry_delay: Door,
) -> None:
    """The open limit is the first sign of the move."""
    dry_delay.closing_delay(20).durations(12, 12).close_limit(True)
    dry_delay.close_limit(False).wait(3000).stop().wait(4000)
    set_up(dry_delay, dry_delay.state == "STOPPED")
    m = dry_delay.mark()
    dry_delay.close().wait(3000).open_limit(True).wait(20000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


@HELD_CLOSE_TO_AN_OPENED_DOOR
def test_held_back_close_at_closed_is_dropped_once_the_door_opens(
    dry_delay: Door,
) -> None:
    dry_delay.closing_delay(5).obstruction_sensor().close_limit(True).wait(5000)
    m = dry_delay.mark()
    dry_delay.close().wait(3500).close_limit(False).wait(4000)
    set_up(dry_delay, dry_delay.states(m)[:1] == ["OPENING"])
    assert dry_delay.actions(m) == [], dry_delay.trace(m)


def test_held_back_close_goes_out_on_a_close_output_to_an_opened_door(
    dry_delay: Door,
) -> None:
    """That output closes it again."""
    m = held_back(dry_delay.discrete_pins())
    dry_delay.wait(1000).open_limit(True).wait(5000)
    set_up(dry_delay, dry_delay.states(m)[:2] == ["CLOSING", "OPEN"])
    assert dry_delay.actions(m) == ["CLOSE"], dry_delay.trace(m)


def test_held_back_move_down_runs_its_time_from_the_close(dry_delay: Door) -> None:
    dry_delay.durations(12, 12).closing_delay(5).open_limit(True)
    m = dry_delay.mark()
    dry_delay.position(0.5).wait(5500).open_limit(False).wait(7000)
    acts = dry_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "STOP"], dry_delay.trace(m)
    assert acts[1].t - acts[0].t == 6000, dry_delay.trace(m)


def test_held_back_toggle_still_stops_a_door_that_closes(dry_delay: Door) -> None:
    """A Toggle asks for a press, not for a closed door."""
    dry_delay.closing_delay(5).open_limit(True)
    m = dry_delay.mark()
    dry_delay.toggle().wait(1000).open_limit(False).wait(5000)
    assert dry_delay.actions(m) == ["TOGGLE"], dry_delay.trace(m)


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
    dry.sync()
    assert dry.state == "STOPPED", dry.trace(m)
    dry.stop().wait(3000)
    assert dry.actions(m) == [], dry.trace(m)


def closing_at_60(dry: Door) -> Door:
    """Closing from open for 4 s of 10: about 60 %."""
    return dry.durations(10, 10).open_limit(True).open_limit(False).wait(4000)


def test_an_obstruction_shown_while_closing_reads_opening(dry: Door) -> None:
    """The opener reverses a closing door when its obstruction sensor trips, and the limit switches
    only report the ends of travel. End to end: checks that read the beam blocked show OBSTRUCTED, and the door, told of it as
    it turns OBSTRUCTED (DoorControl::pin_obstruction()), reports the reversal."""
    closing_at_60(dry)
    m = dry.mark()
    dry.obstruction_checks(500, 0, line_high=True)
    assert dry.obstructions(m) == ["OBSTRUCTED"], dry.trace(m)
    assert dry.states(m) == ["OPENING"], dry.trace(m)
    assert dry.actions(m) == [], dry.trace(m)


def test_obstruction_while_closing_counts_the_position_up(dry: Door) -> None:
    """The estimate turns where the door reversed and runs toward open."""
    closing_at_60(dry)
    dry.pin(True)
    reversed_at = dry.door_position
    assert abs(reversed_at - 0.6) < 0.03, reversed_at
    dry.wait(2000)
    assert abs(dry.door_position - (reversed_at + 0.2)) < 0.03, dry.door_position
    m = dry.mark()
    dry.wait(2000).open_limit(True)
    assert dry.states(m) == ["OPEN"], dry.trace(m)
    assert dry.door_position == 1.0


@pytest.mark.parametrize(
    ("setup", "state"),
    [
        pytest.param(lambda d: d.close_limit(True), "CLOSED", id="closed"),
        pytest.param(
            lambda d: d.close_limit(True).close_limit(False).wait(2000),
            "OPENING",
            id="opening",
        ),
        pytest.param(
            lambda d: (
                d.close_limit(True).close_limit(False).wait(2000).stop().wait(3000)
            ),
            "STOPPED",
            id="stopped",
        ),
        pytest.param(lambda d: d.open_limit(True), "OPEN", id="open"),
    ],
)
def test_obstruction_while_not_closing_changes_nothing(
    dry: Door, setup: Callable[[Door], Door], state: str
) -> None:
    """Only a closing door reverses: at an end, opening or stopped, an obstruction is reported
    by the sensor alone.
    """
    setup(dry.durations(10, 10))
    assert dry.state == state, dry.trace()
    m = dry.mark()
    dry.pin(True)
    assert dry.state == state, dry.trace(m)
    assert dry.states(m) == [], dry.trace(m)
    assert dry.actions(m) == [], dry.trace(m)


def test_obstruction_during_a_move_to_a_position_sends_no_stop(dry: Door) -> None:
    """The reversal ends the move: its STOP would stop the door on the way back up."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.position(0.25).wait(100).open_limit(False).wait(3000)  # closing toward 25 %
    dry.pin(True).wait(10000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


@pytest.mark.parametrize(
    "press",
    [
        pytest.param(lambda d: d.stop(), id="stop"),
        pytest.param(lambda d: d.position(0.25), id="position"),
    ],
)
def test_obstruction_after_a_press_stopped_the_closing_door_leaves_it_stopped(
    dry: Door, press: Callable[[Door], Door]
) -> None:
    """The press has already stopped the door, so the beam break is no reversal: it settles to
    STOPPED, and no other press follows. Were it to open anyway, the open limit reports OPEN.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    press(dry.open_limit(False).wait(3000)).wait(100)
    m = dry.mark()
    dry.pin(True).wait(3000)
    assert dry.states(m) == ["STOPPED"], dry.trace(m)
    assert dry.actions(m) == [], dry.trace(m)
    dry.open_limit(True)
    assert dry.state == "OPEN", dry.trace(m)


def test_obstruction_reversal_with_an_encoder_is_not_corrected(dc: Door) -> None:
    """The opener reverses the closing door: the encoder counts it up, and the board neither
    stops it as a wrong-way start nor closes it again once it rests.
    """
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.close().steps(4, -1, 300)
    dc.pin(True).steps(6, +1, 300).wait(15000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.door_position == 0.52, dc.trace(m)


def test_obstruction_drops_a_toggle_held_back_by_the_closing_delay(
    dry_delay: Door,
) -> None:
    """A Toggle while closing waits out the closing delay: the reversal drops it."""
    dry_delay.durations(10, 10).closing_delay(5)
    dry_delay.open_limit(True).open_limit(False).wait(3000)
    m = dry_delay.mark()
    dry_delay.toggle().wait(100)
    dry_delay.pin(True).wait(6000)
    assert dry_delay.actions(m) == [], dry_delay.trace(m)
    assert dry_delay.state == "OPENING", dry_delay.trace(m)


def test_obstruction_with_an_encoder_cancels_the_position_stop(dc: Door) -> None:
    """The move's deadline passes before the encoder counts the reversal: no STOP."""
    dc.durations(18, 18).obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    # 9 s to 50 %: obstructed 180 ms before its STOP
    dc.position(0.5).steps(50, -1, 180)
    dc.pin(True).steps(2, +1, 300).steps(10, +1, 180).wait(5000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)


def test_obstruction_while_opening_with_an_encoder_changes_nothing(dc: Door) -> None:
    """Only a closing door reverses: an Open runs on to OPEN through an obstruction."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.open().steps(10, +1, 150)
    dc.pin(True).wait(150).soft_stop_steps(40, +1).wait(6000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert dc.states(m) == ["OPENING", "OPEN"], dc.trace(m)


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


@pytest.mark.parametrize(
    "outputs",
    [
        pytest.param(lambda d: d, id="button_only"),
        pytest.param(lambda d: d.discrete_pins(open_fitted=False), id="close_output"),
    ],
)
def test_open_after_a_settled_stop_mid_open_is_two_presses_when_stop_reverses_while_closing(
    dry: Door, outputs: Callable[[Door], Door]
) -> None:
    """With Stop reverses while closing on, the press that sends the door down is followed by one
    that reverses it, released first. A close output changes nothing: the Open has none of its own.
    """
    outputs(dry)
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
    deadline, after a slower beam break or a reverse from the wall button. The return to OPEN
    calls off the move's Stop, though the door had left.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.position(0.25).wait(600).open_limit(False).wait(1000).open_limit(True).wait(
        12000
    )
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "OPEN", dry.trace(m)


def closing_in_the_release_gap(dc: Door, press: str = "stop") -> Door:
    """Close from a count of 10 or more: the encoder counts CLOSING 50 ms into the 100 ms gap
    after the Close press releases, and a `press` (a Door method) 10 ms later waits out the rest
    of it."""
    dc.close().steps(6, -1, 100).wait(50).steps(1, -1).wait(10)
    return getattr(dc, press)()


def test_obstruction_calls_off_a_stop_waiting_for_the_close_press(dry: Door) -> None:
    """A Stop pressed while the Close still holds the button waits for its release and the
    100 ms gap after it; the opener reverses for the beam in that gap, so the Stop is not sent:
    it would halt the reversal, and the door would rest where the board shows OPENING.
    """
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(300).open_limit(False).wait(100).stop()  # 400 ms into the press
    dry.wait(150).pin(True)  # 50 ms into the release gap
    dry.wait(6000).open_limit(True)
    assert pulse_texts(dry, m) == ["tx 1", "tx 0"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "OPEN"], dry.trace(m)


def test_obstruction_with_an_encoder_calls_off_a_stop_waiting_for_the_close_press(
    dc: Door,
) -> None:
    """The encoder twin: CLOSING is counted once the Close releases, the Stop then waits out the
    100 ms gap, and the beam breaks inside it. The encoder counts the door up to OPEN."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    closing_in_the_release_gap(dc).wait(20).pin(True)
    dc.wait(30).soft_stop_steps(57, +1).wait(6000)
    assert pulse_texts(dc, m) == ["tx 1", "tx 0"], dc.trace(m)
    assert dc.state == "OPEN", dc.trace(m)


def test_obstruction_calls_off_a_stop_that_replaced_a_waiting_open(dry: Door) -> None:
    """With discrete controls, an Open asked while the Close holds the line waits for the release,
    and a Stop then replaces it. The door still closes when the beam breaks, so the reversal
    calls the Stop off: sent, it would halt the reversal.
    """
    dry.discrete_pins().durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(300).open_limit(False).wait(100)  # closing, 400 ms into the press
    dry.open().wait(50).stop()  # the Open waits, and the Stop replaces it
    dry.wait(100).pin(True)  # 50 ms into the release gap
    dry.wait(6000).open_limit(True)
    assert pulse_texts(dry, m) == ["close 1", "tx 1", "close 0", "tx 0"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "OPEN"], dry.trace(m)


def test_obstruction_at_the_closed_limit_leaves_a_waiting_open(dry: Door) -> None:
    """As above, but the close limit reports CLOSED while the Open still waits: the door is down,
    so a beam break in the release gap reverses nothing. It reads CLOSED, and the Open goes out.
    """
    dry.discrete_pins().durations(10, 10).obstruction_sensor().open_limit(True)
    # stopped just above the closed end
    dry.open_limit(False).wait(9700).stop().wait(3000)
    m = dry.mark()
    dry.close().wait(100).open()  # the Open waits for the Close press
    dry.wait(200).close_limit(True)
    assert dry.state == "CLOSED", dry.trace(m)
    closed = dry.mark()
    dry.wait(250).pin(True)  # 50 ms into the release gap
    dry.wait(1000)
    assert dry.states(closed) == [], dry.trace(m)
    assert dry.state == "CLOSED", dry.trace(m)
    assert pulse_texts(dry, closed) == [
        "close 0",
        "tx 0",
        "open 1",
        "tx 1",
        "open 0",
        "tx 0",
    ], dry.trace(m)


@pytest.mark.parametrize("press", ["stop", "open"])
def test_a_stop_called_off_unsent_leaves_the_position_estimate_running(
    dry: Door, press: str
) -> None:
    """The waiting Stop (or Open, a press of the single button) never went out, so the door never
    stopped: the reversal starts from where it reversed (0.25 s into a 10 s close), as without
    the press, not from where it was asked."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    dry.close().wait(300).open_limit(False).wait(100)
    getattr(dry, press)()
    dry.wait(150).pin(True)
    assert (dry.state, dry.door_position) == ("OPENING", 0.975)


@pytest.mark.parametrize("press", ["stop", "open"])
def test_a_stop_waiting_for_the_close_press_freezes_the_estimate_when_it_goes_out(
    dry: Door, press: str
) -> None:
    """The Stop (or Open, a press of the single button) asked 0.1 s into the close goes out 0.3 s
    into it, after the release gap: the door stops there."""
    dry.durations(10, 10).open_limit(True)
    dry.close().wait(300).open_limit(False).wait(100)
    getattr(dry, press)()
    dry.wait(200)
    assert dry.door_position == 0.97
    dry.wait(5000)
    assert (dry.state, dry.door_position) == ("STOPPED", 0.97)


@pytest.mark.parametrize(
    ("press", "controls"),
    [
        pytest.param("stop", False, id="stop"),
        pytest.param("open", False, id="open_one_button"),
        pytest.param("open", True, id="open_discrete"),
    ],
)
def test_a_reversal_that_calls_off_a_waiting_press_still_learns_the_open_end(
    dc: Door, press: str, controls: bool
) -> None:
    """Only the closed end is learned. The Stop or Open waiting for the Close press never went out,
    so the door that reverses up to the open end and stops there by itself reads OPENING, then
    OPEN, never STOPPED, and learns that end."""
    dc.load(0, 0, 10, True, False)
    dc.obstruction_sensor().discrete_pins(controls)
    m = dc.mark()
    closing_in_the_release_gap(dc, press).wait(20).pin(True)
    dc.wait(30).steps(4, +1, 150)
    for gap in (300, 500):
        dc.wait(gap - 1).steps(1, +1)
    dc.wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.calibration == (0, 9, 9, True, True), dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "OPEN"], dc.trace(m)


def test_an_open_waiting_for_the_close_press_reverses_and_learns_the_open_end(
    dc: Door,
) -> None:
    """The Open waiting for the Close press goes out by the opener's own Open input once that
    press releases (the beam clear) and sends the door up: the press counts as a possible stop
    only for the encoder's coast after it, so the door that runs up to the open end, slowing into
    it, and stops there by itself reads OPEN and learns that end."""
    dc.load(0, 0, 60, True, False)
    dc.obstruction_sensor().discrete_pins()
    m = dc.mark()
    closing_in_the_release_gap(dc, "open")
    dc.wait(300).soft_stop_steps(46, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE", "OPEN"], dc.trace(m)
    assert dc.calibration == (0, 99, 99, True, True), dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "OPEN"], dc.trace(m)


def test_a_stop_waiting_for_the_close_press_still_stops_calibration(dc: Door) -> None:
    """The Stop goes out once the Close releases: where the door coasts to rest is no end."""
    dc.load(0, 0, 10, True, False)
    dc.obstruction_sensor()
    m = dc.mark()
    closing_in_the_release_gap(dc).wait(100).steps(1, -1).wait(6000)
    assert dc.calibration == (0, 0, 2, True, False), dc.trace(m)
    assert dc.states(m)[-1] == "STOPPED", dc.trace(m)


def test_obstruction_calls_off_the_stop_before_a_position_move_so_the_open_end_reads_open(
    dc: Door,
) -> None:
    """A move to 80 % asked while the door closes needs a STOP first, which waits for the Close press
    to release. The beam breaks first: that STOP never goes out, and the reversal that runs up to the
    open end reads OPEN, not a stop short.
    """
    dc.discrete_pins().durations(10, 10).obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    dc.close().steps(12, -1, 50).position(0.8)  # its STOP waits for the release
    dc.pin(True).wait(30).soft_stop_steps(20, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "OPEN"], dc.trace(m)


def opening(d: Door) -> Door:
    """Stop reverses while closing on, the door opening for 3 s."""
    d.durations(10, 10).stop_reverses_while_closing()
    return d.close_limit(True).close_limit(False).wait(3000)


def open_at_rest(d: Door) -> Door:
    """From opening(): stopped and settled, then an Open, which sends the door down first (its
    press at 7000 ms in pulses() from the mark after opening()) and runs again once that press
    releases."""
    d.stop().wait(3000).open()
    assert d.state == "CLOSING", d.trace()
    return d


@pytest.mark.parametrize(
    "read_ms",
    [
        pytest.param(300, id="while_the_press_holds"),
        pytest.param(695, id="break_at_550"),
        pytest.param(735, id="break_10ms_before_the_release"),
    ],
)
def test_obstruction_read_after_the_release_still_calls_off_the_open_run_again(
    dry: Door, read_ms: int
) -> None:
    """The beam breaks just before the Open would run again (600 ms after its first press), and
    ObstructionInput::loop() counts it as the reversal up to 145 ms later, after that moment: with a sensor
    fitted the second press waits for that read, so the reversal calls it off."""
    opening(dry.obstruction_sensor())
    m = dry.mark()
    open_at_rest(dry).wait(read_ms).pin(True).wait(10000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert pulses(dry, m) == [*press(4000), *press(7000)], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "CLOSING", "OPENING"], dry.trace(m)


def test_obstruction_calls_off_an_open_waiting_to_run_again(dry: Door) -> None:
    """The beam breaks while the Open's first press still holds: the opener reverses the door up
    itself, so the second press would only stop it, and its timer is cancelled."""
    opening(dry.obstruction_sensor())
    m = dry.mark()
    open_at_rest(dry).wait(300)
    assert dry.timer_pending("command_rerun"), dry.trace(m)
    dry.pin(True)
    assert not dry.timer_pending("command_rerun"), dry.trace(m)
    dry.wait(10000)
    assert dry.actions(m) == ["STOP", "OPEN"], dry.trace(m)
    assert pulses(dry, m) == [*press(4000), *press(7000)], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "CLOSING", "OPENING"], dry.trace(m)


def test_an_open_run_again_waits_for_the_obstruction_read_while_the_beam_is_clear(
    dry: Door,
) -> None:
    """The beam stays clear: the Open's second press goes out once the obstruction checks cover
    its moment, OBSTRUCTION_READ_MS after it."""
    opening(dry.obstruction_sensor())
    m = dry.mark()
    open_at_rest(dry).wait(10000)
    assert pulses(dry, m) == [
        *press(4000),
        *press(7000),
        *press(7000 + RERUN_MS + OBSTRUCTION_READ_MS),
    ], dry.trace(m)


def test_a_beam_break_read_just_before_the_open_is_due_calls_it_off(dry: Door) -> None:
    """The check that reads the break comes 10 ms before the Open's second press would go out: the
    reversal calls it off. Sent then, it would stop the reversing door."""
    opening(dry.obstruction_sensor())
    m = dry.mark()
    open_at_rest(dry).wait(RERUN_MS + 90).obstruction_checks(100, 0, line_high=True)
    dry.wait(6000)
    assert pulses(dry, m) == [*press(4000), *press(7000)], dry.trace(m)
    assert dry.states(m) == ["STOPPED", "CLOSING", "OPENING"], dry.trace(m)


def test_a_flickering_beam_does_not_hold_a_waiting_press_back(dry: Door) -> None:
    """No gap is long enough for a beam break: the press goes out after its one wait."""
    opening(learn_obstruction_rate(dry.obstruction_sensor()))
    m = dry.mark()
    open_at_rest(dry).wait(RERUN_MS + 90)
    for _ in range(20):
        flickers(dry, [10]).obstruction_checks(100, OBSTRUCTION_RATE)
    assert pulses(dry, m)[4:] == press(7000 + RERUN_MS + OBSTRUCTION_READ_MS), (
        dry.trace(m)
    )


def test_a_stop_during_the_obstruction_read_wait_goes_out_and_the_open_does_not(
    dry: Door,
) -> None:
    """Last press wins: a Stop pressed while the Open's second press waits for the obstruction
    read goes out at once, and the Open never runs again."""
    opening(dry.obstruction_sensor())
    m = dry.mark()
    open_at_rest(dry).wait(650).stop().wait(6000)
    assert dry.actions(m) == ["STOP", "OPEN", "STOP"], dry.trace(m)
    assert pulses(dry, m) == [*press(4000), *press(7000), *press(7650)], dry.trace(m)


@pytest.mark.parametrize("break_ms", [20, 500])
def test_a_beam_break_counted_after_the_stop_went_out_leaves_the_door_stopped(
    dry: Door, break_ms: int
) -> None:
    """The beam breaks soon after a Stop went out: the press has stopped the door, reversing or not, so it
    settles to STOPPED where it is."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    learn_obstruction_rate(dry)
    m = dry.mark()
    dry.close().wait(100).open_limit(False).wait(2000).stop().wait(break_ms)
    dry.obstruction_checks(300, 0, line_high=True)
    stopped_at = dry.position
    dry.wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "STOPPED"], dry.trace(m)
    assert dry.position == stopped_at, dry.trace(m)


def test_an_open_behind_a_stop_goes_out_though_the_beam_breaks_as_it_settles(
    dry: Door,
) -> None:
    """The Open waits behind the Stop's settle time: a beam break then is no reversal, as the door
    is stopped, so the Open still goes out."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(100).open_limit(False).wait(2000).stop().wait(100).open()
    dry.obstruction_checks(300, 0, line_high=True).wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP", "OPEN"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "STOPPED", "OPENING"], dry.trace(m)


def test_a_stop_pressed_after_the_reversal_goes_out(dry: Door) -> None:
    """The reversal calls off only what waited before it: a Stop pressed once the door reads
    OPENING goes out and stops it."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(100).open_limit(False).wait(2000).pin(True)
    dry.wait(1000).stop().wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "STOPPED"], dry.trace(m)


def test_a_stop_pressed_after_the_reversal_waits_for_the_close_press_and_goes_out(
    dry: Door,
) -> None:
    """The beam breaks while the Close press still holds the line; a Stop pressed after the
    reversal waits for that press to release, then goes out (the door reads OPENING, so it does
    not wait for an obstruction read)."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(100).open_limit(False).wait(200).pin(True)
    dry.wait(100).stop().wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert pulse_texts(dry, m) == ["tx 1", "tx 0", "tx 1", "tx 0"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "STOPPED"], dry.trace(m)


def test_a_stop_pressed_after_the_reversal_goes_out_though_the_beam_breaks_again(
    dry: Door,
) -> None:
    """With discrete controls, the beam breaks, clears and breaks again while the Close press still
    holds the line. The Stop pressed after the reversal waits for that press; the second break
    finds the door opening, so it calls nothing off and the Stop goes out."""
    dry.discrete_pins().durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(100).open_limit(False).wait(50).pin(True).wait(100).pin(False)
    dry.wait(50).stop().wait(50).pin(True).wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "STOPPED"], dry.trace(m)


def test_a_stop_pressed_after_an_encoder_counted_reversal_goes_out(dc: Door) -> None:
    """The encoder twin: a Stop pressed once the encoder counts the reversal goes out."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.close().steps(4, -1, 300).pin(True)
    dc.wait(100).steps(4, +1, 150).stop().wait(100).steps(1, +1).wait(5000)
    assert dc.actions(m) == ["CLOSE", "STOP"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "STOPPED"], dc.trace(m)


def test_an_open_run_again_without_an_obstruction_sensor_does_not_wait(
    dry: Door,
) -> None:
    """No obstruction sensor: nothing to read, so the second press goes out as the first
    releases."""
    opening(dry)
    m = dry.mark()
    open_at_rest(dry).wait(10000)
    assert pulses(dry, m) == [*press(4000), *press(7000), *press(7000 + RERUN_MS)], (
        dry.trace(m)
    )


def test_obstruction_read_after_the_release_still_calls_off_a_waiting_stop(
    dry: Door,
) -> None:
    """A Stop waiting for the Close press, the beam breaking 10 ms before that press's release
    gap ends and counted 145 ms later: the Stop waits for the read, and the reversal calls it off."""
    dry.durations(10, 10).obstruction_sensor().open_limit(True)
    m = dry.mark()
    dry.close().wait(300).open_limit(False).wait(100).stop()  # 400 ms into the press
    dry.wait(190 + 145).pin(True)  # the gap ends at 600 ms
    dry.wait(6000).open_limit(True)
    assert pulse_texts(dry, m) == ["tx 1", "tx 0"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING", "OPEN"], dry.trace(m)


def test_a_limit_switch_says_nothing_with_an_encoder(dc: Door) -> None:
    """The config allows none there: the encoder shows the door."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close_limit(True)
    assert dc.states(m) == [], dc.trace(m)


def test_a_close_switch_that_turns_on_at_the_open_end_is_ignored(dry: Door) -> None:
    """Both switches on: one is stuck. The door reads OPEN, as a press at CLOSED would go out with
    the beam blocked too, and could close the door."""
    dry.open_limit(True).wait(1000).close_limit(True)
    assert dry.state == "OPEN", dry.trace()


def test_a_stuck_close_switch_does_not_hide_the_door_closing(dry: Door) -> None:
    """The close switch stays on: the open switch releasing still shows the door closing."""
    dry.close_limit(True).wait(1000).open_limit(True).wait(1000).open_limit(False)
    assert dry.state == "CLOSING", dry.trace()


def opening_near_the_open_end(dry: Door) -> int:
    """Stopped 2 s below the open limit, then an Open 0.1 s ago whose press still holds."""
    dry.durations(10, 10).open_limit(True).open_limit(False).wait(2000).stop().wait(
        3000
    )
    m = dry.mark()
    dry.open().wait(100)
    return m


def test_a_close_behind_a_stop_dropped_at_the_open_limit_still_goes_out(
    dry: Door,
) -> None:
    """A Close pressed while the Open press holds waits for a Stop first. The open limit turns on
    before that Stop goes out: the Stop is dropped, and the Close runs from the limit."""
    m = opening_near_the_open_end(dry)
    dry.close().wait(100).open_limit(True).wait(3000)
    assert dry.actions(m) == ["OPEN", "TOGGLE"], dry.trace(m)


def test_a_position_move_behind_a_stop_dropped_at_the_open_limit_still_runs(
    dry: Door,
) -> None:
    """As above with a move to 50 % instead of the Close: it closes from the limit, then stops."""
    m = opening_near_the_open_end(dry)
    dry.position(0.5).wait(100).open_limit(True).wait(1000).open_limit(False)
    dry.wait(9000)
    assert dry.actions(m) == ["OPEN", "CLOSE", "STOP"], dry.trace(m)


def test_obstruction_after_a_toggle_replaces_the_stop_before_a_position_move_reads_open(
    dc: Door,
) -> None:
    """A Toggle replaces the waiting STOP before a position move, then the beam breaks and the reversal calls the
    Toggle off: neither went out, so the run up to the open end reads OPEN."""
    dc.discrete_pins().durations(10, 10).obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    dc.close().steps(12, -1, 50).position(0.8)  # its STOP waits for the release
    dc.toggle().wait(10).pin(True)
    dc.wait(30).soft_stop_steps(20, +1).wait(6000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.states(m) == ["CLOSING", "OPENING", "OPEN"], dc.trace(m)


def at_open(d: Door) -> Door:
    """At rest at the open limit, with an obstruction sensor and 10 s moves."""
    return d.durations(10, 10).obstruction_sensor().open_limit(True).wait(5000)


def at_closed(d: Door) -> Door:
    """At rest at the closed limit, with an obstruction sensor and 10 s moves."""
    return d.durations(10, 10).obstruction_sensor().close_limit(True).wait(5000)


def test_a_second_close_before_the_open_limit_releases_sends_nothing(dry: Door) -> None:
    """#863: the door closes, though its filtered limit switch still shows OPEN."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(400).close().wait(100).open_limit(False).wait(3000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_a_second_open_before_the_closed_limit_releases_sends_nothing(
    dry: Door,
) -> None:
    """#863 the other way."""
    at_closed(dry)
    m = dry.mark()
    dry.open().wait(400).open().wait(100).close_limit(False).wait(3000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)
    assert dry.state == "OPENING", dry.trace(m)


def test_a_second_close_without_an_obstruction_sensor_sends_nothing(dry: Door) -> None:
    """The Close goes out as a Toggle there."""
    dry.durations(10, 10).open_limit(True).wait(5000)
    m = dry.mark()
    dry.close().wait(400).close().wait(100).open_limit(False).wait(3000)
    assert dry.actions(m) == ["TOGGLE"], dry.trace(m)


def test_a_stop_before_the_open_limit_releases_stops_the_door(dry: Door) -> None:
    """#863: it goes out once the button is released, and the door settles to STOPPED."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(100).stop().wait(400).open_limit(False).wait(3000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


def test_a_stop_before_the_open_limit_releases_holds_the_position(dry: Door) -> None:
    """The switch releases after the Stop went out: the stopped door does not count as closing."""
    at_open(dry)
    dry.close().wait(700).stop().wait(100).open_limit(False).wait(3000)
    assert dry.state == "STOPPED", dry.trace()
    assert dry.door_position > 0.98, dry.trace()


def test_a_close_after_that_stop_is_sent(dry: Door) -> None:
    """The Stop ended the move, so the next Close is no repeat of the first."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(700).stop().wait(100).close().open_limit(False).wait(2300)
    assert dry.actions(m) == ["CLOSE", "STOP", "CLOSE"], dry.trace(m)


def test_a_close_before_the_closed_limit_releases_stops_the_open_first(
    dry: Door,
) -> None:
    at_closed(dry)
    m = dry.mark()
    dry.open().wait(700).close().wait(100).close_limit(False).wait(5000)
    assert dry.actions(m) == ["OPEN", "STOP", "CLOSE"], dry.trace(m)


def test_a_second_position_before_the_open_limit_releases_stops_the_door_first(
    dry: Door,
) -> None:
    """Not the same press again, which would stop the door and leave it there."""
    at_open(dry)
    m = dry.mark()
    dry.position(0.25).wait(700).position(0.5).wait(100).open_limit(False).wait(1000)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)


@pytest.mark.parametrize("press", ["toggle", "open"])
def test_a_press_before_the_open_limit_releases_settles_to_stopped(
    dry: Door, press: str
) -> None:
    """The last press wins, though the limit switch still shows OPEN. With one button it stops the door."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(700)
    getattr(dry, press)().wait(100).open_limit(False).wait(3000)
    assert dry.actions(m) == ["CLOSE", press.upper()], dry.trace(m)
    assert dry.state == "STOPPED", dry.trace(m)


@pytest.mark.parametrize("press", ["stop", "open"])
def test_a_press_with_the_beam_blocked_before_the_open_limit_releases_is_sent(
    dry: Door, press: str
) -> None:
    """The opener may not react to the beam: a door that may be closing is stopped or turned."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(600).obstruction_checks(200, 0, line_high=True)
    getattr(dry, press)().wait(1000)
    assert dry.actions(m) == ["CLOSE", press.upper()], dry.trace(m)


def test_a_close_the_opener_missed_can_be_repeated_after_two_seconds(dry: Door) -> None:
    at_open(dry)
    m = dry.mark()
    dry.close().wait(1900).close().wait(200)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    dry.close().wait(1000)
    assert dry.actions(m) == ["CLOSE", "CLOSE"], dry.trace(m)


@pytest.mark.parametrize("press", ["stop", "open"])
def test_a_press_two_seconds_after_a_close_the_opener_missed_sends_nothing(
    dry: Door, press: str
) -> None:
    at_open(dry)
    m = dry.mark()
    dry.close().wait(2100)
    getattr(dry, press)().wait(1000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)


def test_a_door_back_at_its_end_within_two_seconds_is_at_rest(dry: Door) -> None:
    """The limit switch released and is reached again: it shows where the door is."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(600).open_limit(False).wait(600).open_limit(True).stop().wait(1000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)


def test_a_short_position_move_that_never_leaves_the_open_limit_sends_no_stop(
    dry: Door,
) -> None:
    """Its Stop falls due 1.5 s after the Close, while the door still counts as moving."""
    at_open(dry)
    m = dry.mark()
    dry.position(0.85).wait(5000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)


def test_a_close_calls_off_a_stop_still_waiting_for_the_close_press(dry: Door) -> None:
    """#863 as reported: Close, Stop at +100 ms, Close at +400 ms. The last press wins: the Stop has
    not gone out, and the door closes as asked."""
    at_open(dry)
    m = dry.mark()
    dry.close().wait(100).stop().wait(300).close().wait(100).open_limit(False)
    dry.wait(5000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    assert dry.state == "CLOSING", dry.trace(m)


def test_an_open_during_the_close_press_goes_out_after_it(dry: Door) -> None:
    at_open(dry)
    m = dry.mark()
    dry.close().wait(100).open().wait(1000)
    assert dry.actions(m) == ["CLOSE", "OPEN"], dry.trace(m)


def turned_back(d: Door) -> Door:
    """At the open limit, sent down and up again by its open output before the filtered limit switch
    released."""
    return at_open(d.discrete_pins()).close().wait(700).open().wait(100)


def test_an_open_output_turns_the_door_back_to_open(dry: Door) -> None:
    """The limit switch never releases: it is read again 2 s after the Open."""
    turned_back(dry)
    assert dry.actions() == ["CLOSE", "OPEN"], dry.trace()
    assert dry.state == "OPENING", dry.trace()
    dry.wait(2000)
    assert dry.state == "OPEN", dry.trace()


def test_a_late_release_of_the_open_limit_keeps_a_door_turned_back_opening(
    dry: Door,
) -> None:
    turned_back(dry).open_limit(False).wait(3000)
    assert dry.state == "OPENING", dry.trace()
    dry.open_limit(True)
    assert dry.state == "OPEN", dry.trace()


def test_a_door_turned_back_by_its_open_output_keeps_the_open_position(
    dry: Door,
) -> None:
    turned_back(dry).wait(1000)
    assert dry.door_position == 1.0, dry.trace()
    dry.open_limit(False).stop().wait(3000)
    assert dry.state == "STOPPED", dry.trace()
    assert dry.door_position == 1.0, dry.trace()


def test_an_open_output_turning_back_a_position_move_keeps_the_open_position(
    dry: Door,
) -> None:
    """The distance of the move to 50% is no longer counted."""
    at_open(dry.discrete_pins())
    dry.position(0.5).wait(700).open().wait(1000)
    assert dry.actions() == ["CLOSE", "OPEN"], dry.trace()
    assert dry.state == "OPENING", dry.trace()
    assert dry.door_position == 1.0, dry.trace()


def test_a_stop_after_an_open_output_turned_the_door_back_is_sent(dry: Door) -> None:
    turned_back(dry).wait(500).stop().wait(100)
    assert dry.actions() == ["CLOSE", "OPEN", "STOP"], dry.trace()


def test_a_close_after_a_late_release_of_the_open_limit_is_sent(dry: Door) -> None:
    turned_back(dry).open_limit(False).wait(500).close().wait(3000)
    assert dry.actions() == ["CLOSE", "OPEN", "STOP", "CLOSE"], dry.trace()
    assert dry.state == "CLOSING", dry.trace()


@pytest.mark.parametrize("released_ms", [1100, 1900])
def test_a_short_position_move_stops_once_the_open_limit_releases(
    dry: Door, released_ms: int
) -> None:
    """Its Stop is due 1 s after the Close, before the filtered limit switch shows that the door left."""
    at_open(dry)
    m = dry.mark()
    dry.position(0.9).wait(released_ms)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)
    dry.open_limit(False).wait(100)
    assert dry.actions(m) == ["CLOSE", "STOP"], dry.trace(m)


def test_a_short_position_move_replaced_while_its_stop_waits_sends_no_stop(
    dry: Door,
) -> None:
    at_open(dry)
    m = dry.mark()
    dry.position(0.9).wait(1200).close().open_limit(False).wait(3000)
    assert dry.actions(m) == ["CLOSE"], dry.trace(m)


def test_a_close_after_a_missed_position_press_is_not_stopped(dry: Door) -> None:
    """The move's Stop would still wait until 3 s."""
    at_open(dry)
    m = dry.mark()
    dry.position(0.9).wait(2100).close().wait(500).open_limit(False).wait(3000)
    assert dry.actions(m) == ["CLOSE", "CLOSE"], dry.trace(m)


def closed_again_near_open(d: Door) -> Door:
    """Stopped before the filtered limit switch showed that the door left OPEN, then closed again 5 s
    later: that press reverses the door's last move, and it opens."""
    at_open(d)
    return d.close().wait(100).stop().wait(700).open_limit(False).wait(5000).close()


def test_a_close_after_a_stop_near_open_waits_for_the_open_limit(dry: Door) -> None:
    """The door is back at its open end after 0.6 s, the filtered limit switch shows it 0.5 s later. A
    STOP in between would start it again."""
    closed_again_near_open(dry).wait(1100).open_limit(True).wait(1000)
    assert dry.actions() == ["CLOSE", "STOP", "CLOSE", "CLOSE"], dry.trace()
    dry.open_limit(False).wait(5000)
    assert dry.actions() == ["CLOSE", "STOP", "CLOSE", "CLOSE"], dry.trace()
    assert dry.state == "CLOSING", dry.trace()


def test_a_door_opening_again_near_open_keeps_the_open_position(dry: Door) -> None:
    """The Stop left the position at 100%: there is nothing to count on the way back up."""
    closed_again_near_open(dry).wait(1000)
    assert dry.state == "OPENING", dry.trace()
    assert dry.door_position == 1.0, dry.trace()


def test_a_close_after_a_stop_near_open_is_sent_without_the_open_limit(
    dry: Door,
) -> None:
    """The limit switch shows no change: the CLOSE goes out once the wait ends."""
    closed_again_near_open(dry).wait(5000)
    assert dry.actions() == ["CLOSE", "STOP", "CLOSE", "CLOSE"], dry.trace()
    assert dry.state == "CLOSING", dry.trace()


def test_an_open_after_a_stop_near_open_goes_on_opening(dry: Door) -> None:
    """The position reads 100% before the open limit is reached. The press that reverses the last move
    closes the door, so the Open goes out again and no Close waits behind it."""
    dry.durations(10, 10).stop_reverses_while_closing()
    dry.close_limit(True).open().wait(300).close_limit(False).wait(11_000)
    assert dry.stop().wait(3000).door_position == 1.0, dry.trace()
    m = dry.mark()
    dry.open().wait(5000)
    assert dry.actions(m) == ["OPEN", "OPEN"], dry.trace(m)
    assert dry.states(m) == ["CLOSING", "OPENING"], dry.trace(m)


def test_a_stop_while_a_close_near_open_waits_leaves_the_door_open(dry: Door) -> None:
    closed_again_near_open(dry).wait(700).stop().wait(400).open_limit(True).wait(5000)
    assert dry.actions() == ["CLOSE", "STOP", "CLOSE"], dry.trace()
    assert dry.state == "OPEN", dry.trace()


def test_a_move_from_an_unknown_position_ends_with_its_stop(dry: Door) -> None:
    """Booted between the limits, and the opener ignored the Open. The STOP leaves the door unknown and
    nothing waits behind it: an Open goes out at once, not at a limit."""
    dry.durations(3, 3).position(0.5).wait(10_000)
    assert dry.actions() == ["OPEN", "STOP"], dry.trace()
    assert dry.state == "UNKNOWN", dry.trace()
    m = dry.mark()
    dry.open().wait(1000)
    assert dry.actions(m) == ["OPEN"], dry.trace(m)


@HELD_CLOSE_TO_AN_OPENED_DOOR
def test_a_held_back_close_dropped_as_the_door_opens_leaves_a_moves_stop(
    dry_delay: Door,
) -> None:
    """The door leaves CLOSED late for a move to 10 %, during the closing delay of a Close. That cannot
    be told from a remote's Open: the Close is dropped, and the move's STOP still goes out."""
    dry_delay.obstruction_sensor().closing_delay(2).durations(12, 12)
    dry_delay.close_limit(True).position(0.1).wait(2000).close()
    m = dry_delay.mark()
    dry_delay.close_limit(False).wait(8000)
    assert dry_delay.actions(m) == ["STOP"], dry_delay.trace(m)
