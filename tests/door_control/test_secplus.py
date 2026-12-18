"""Security+ 2.0 boards, where the opener reports the door state and the encoder, if fitted,
adds position and manual-operation detection. Tests marked known_bug are cases main gets wrong,
written as the behaviour wanted."""

from __future__ import annotations

import pytest

from .door import Door, known_bug


def test_protocol_states_are_published(sp2: Door) -> None:
    sp2.received("CLOSED")
    m = sp2.mark()
    sp2.received("OPENING").received("OPEN")
    assert sp2.states(m) == ["OPENING", "OPEN"]
    assert sp2.door_position == 1.0


def test_close_from_open_toggles_without_obstruction_sensor(sp2: Door) -> None:
    sp2.received("OPEN")
    sp2.close()
    assert sp2.actions() == ["TOGGLE"]


def test_close_from_open_with_obstruction_sensor(sp2: Door) -> None:
    sp2.obstruction_sensor()
    sp2.received("OPEN")
    sp2.close()
    assert sp2.actions() == ["CLOSE"]


def test_close_while_opening_waits_for_stopped(sp2: Door) -> None:
    sp2.obstruction_sensor()  # an opener with sensors takes CLOSE
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close()
    assert sp2.actions(m) == ["STOP"]
    sp2.wait(500).received("STOPPED")
    assert sp2.actions(m) == ["STOP", "CLOSE"]


@known_bug(
    "A Close queued while opening goes out as CLOSE, which an opener without obstruction sensors ignores"
)
def test_close_while_opening_without_obstruction_sensor_toggles_once_stopped(
    sp2: Door,
) -> None:
    """#598: openers without obstruction sensors ignore CLOSE, so the Close that waited for the
    stop goes out as TOGGLE, as a Close from STOPPED does.
    """
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("STOPPED")
    assert sp2.actions(m) == ["STOP", "TOGGLE"], sp2.trace(m)


def test_queued_close_expires_after_two_seconds(sp2: Door) -> None:
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(2500).received("STOPPED")
    assert sp2.actions(m) == ["STOP"]


def test_position_move_from_durations(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED")
    m = sp2.mark()
    sp2.position(0.3)
    assert sp2.logs("Moving to position 0.30 in 3.0s", m)
    sp2.received("OPENING").wait(3000)
    assert sp2.actions(m) == ["OPEN", "STOP"]


def test_learns_opening_duration(sp2: Door) -> None:
    sp2.received("CLOSED").received("OPENING").wait(12000).received("OPEN")
    assert sp2.duration() == 12.0


def test_encoder_direction_follows_the_protocol(sp2_enc: Door) -> None:
    """Security+ boards learn Encoder Reverse from the first move the opener reports."""
    d = sp2_enc.calibrated(at=100)
    d.received("OPEN")
    assert not d.reversed
    d.close().steps(1, +1)
    m = d.mark()
    d.received("CLOSING")
    assert d.reversed
    assert d.logs("Auto-calibrated encoder direction: reverse_encoder=1", m)


def test_encoder_direction_is_not_learned_from_the_last_move(sp2_enc: Door) -> None:
    """A CLOSING report before the first closing step must not compare against the opening steps."""
    d = sp2_enc.calibrated(at=50)
    d.received("STOPPED").received("OPENING").steps(1, +1).received("STOPPED").wait(
        3000
    )
    d.received("CLOSING")
    assert not d.reversed
    # The first closing step agrees with the report, so the direction stays as it was
    d.steps(1, -1)
    assert not d.reversed
    assert not d.logs("Auto-calibrated encoder direction")


def test_manual_move_seen_only_by_the_encoder(sp2_enc: Door) -> None:
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    m = d.mark()
    d.steps(4, +1, 300)
    assert d.states(m) == ["OPENING"]
    assert d.manually_operated
    # While latched, a protocol state that disagrees with the encoder is dropped
    d.received("CLOSED")
    assert d.state == "OPENING"
    assert d.logs("Dropping protocol state CLOSED due to latched manual operation", m)


def test_position_timer_stop_with_encoder_is_stopped(sp2_enc: Door) -> None:
    d = sp2_enc.calibrated(at=0).durations(10, 10)
    d.received("CLOSED")
    m = d.mark()
    d.position(0.5)
    d.received("OPENING").steps(50, +1, 100).wait(200)
    assert d.actions(m) == ["OPEN", "STOP"]
    d.received("STOPPED").wait(3000)
    assert d.state == "STOPPED"
    assert d.calibration[:2] == (0, 100)


def test_position_is_estimated_during_a_move(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED").received("OPENING")
    sp2.wait(2000)
    assert sp2.door_position == 0.2
    sp2.wait(3000)
    assert sp2.door_position == 0.5


def test_early_stop_cancels_the_position_timer(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED")
    m = sp2.mark()
    sp2.position(0.5)
    sp2.received("OPENING").wait(2000).received("STOPPED").wait(6000)
    assert sp2.actions(m) == ["OPEN"], sp2.trace(m)
    assert sp2.door_position == 0.2


def test_reaching_open_cancels_the_position_timer(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED")
    m = sp2.mark()
    sp2.position(0.8)
    sp2.received("OPENING").wait(3000).received("OPEN").wait(6000)
    assert sp2.actions(m) == ["OPEN"], sp2.trace(m)


def test_next_move_does_not_reuse_the_last_direction(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED").received("OPENING").wait(4000)
    sp2.received("STOPPED")
    assert sp2.door_position == 0.4
    sp2.received("CLOSING").wait(2000)
    assert sp2.door_position == 0.2


def test_close_queued_behind_a_stop_uses_the_toggle_fallback(sp2_enc: Door) -> None:
    """A Close while the door still closes after a Stop is sent through door_close() at STOPPED.

    With no obstruction sensor detected, door_close() falls back to TOGGLE at STOPPED, since some
    openers ignore an explicit CLOSE.
    """
    d = sp2_enc.calibrated(at=100)
    d.received("OPEN")
    d.close().received("CLOSING").steps(20, -1, 100)
    m = d.mark()
    d.stop().wait(100).close().steps(2, -1, 100)
    d.received("STOPPED").wait(100)
    assert d.actions(m) == ["STOP", "TOGGLE"], d.trace(m)


@known_bug(
    "A Close while opening is dropped when the door opens all the way instead of stopping"
)
def test_close_while_opening_is_sent_if_the_door_opens_instead(sp2: Door) -> None:
    """The STOP did not land before the door reached the open end: it is at rest, so close it."""
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    # Through door_close(): without an obstruction sensor the opener may ignore CLOSE, so TOGGLE
    assert sp2.actions(m) == ["STOP", "TOGGLE"], sp2.trace(m)


@known_bug(
    "A Close while opening is dropped when the door opens all the way instead of stopping"
)
def test_close_while_opening_is_sent_as_close_with_an_obstruction_sensor(
    sp2: Door,
) -> None:
    sp2.obstruction_sensor().received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    assert sp2.actions(m) == ["STOP", "CLOSE"], sp2.trace(m)


@known_bug(
    "Auto-calibration compares a CLOSING report against the opening direction still latched"
)
def test_encoder_direction_waits_for_the_new_move_to_latch(sp2_enc: Door) -> None:
    """The first closing step after an opening move does not flip the travel latch yet: a CLOSING
    report then must not compare against the opening direction it still holds.
    """
    d = sp2_enc.calibrated(at=50)
    d.received("STOPPED").received("OPENING").steps(5, +1, 300).received("STOPPED")
    d.wait(1000)
    m = d.mark()
    d.steps(1, -1).received("CLOSING")
    assert not d.reversed, d.trace(m)
    assert not d.logs("Auto-calibrated encoder direction", m), d.trace(m)


@known_bug(
    "#314: a position request a hair from the current one sends a move and a STOP too soon to land"
)
def test_position_request_at_the_current_position_does_not_move(sp2: Door) -> None:
    """After a move to 50%, the estimate is 0.51; asking for 50% again is a 0.1 s move, so the STOP
    goes out 99 ms after the CLOSE, before even the CLOSE's release packet. The opener misses the
    STOP and the door runs all the way to the end.
    """
    sp2.durations(10, 10).received("CLOSED")
    sp2.position(0.5).received("OPENING").wait(5100).received("STOPPED").wait(500)
    if sp2.door_position == 0.5:
        # Not an AssertionError, so the expected failure cannot hide a setup that lost the offset
        pytest.fail("setup no longer leaves the estimate off 0.50")
    m = sp2.mark()
    sp2.position(0.5).wait(3000)
    assert sp2.actions(m) == [], sp2.trace(m)


def test_opener_report_within_half_a_second_is_not_manual(sp2_enc: Door) -> None:
    """The opener reports the move shortly after the encoder sees it: not a manual move."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    m = d.mark()
    d.steps(3, +1, 200)  # 400 ms of motion the opener has not reported yet
    assert not d.manually_operated, d.trace(m)
    assert d.state == "CLOSED", d.trace(m)
    d.received("OPENING").steps(10, +1, 200)
    assert not d.manually_operated, d.trace(m)
    assert d.states(m) == ["OPENING"], d.trace(m)


def test_manual_operation_clears_when_the_opener_reports_motion(sp2_enc: Door) -> None:
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    d.steps(4, +1, 300)
    assert d.manually_operated
    d.received("OPENING")
    assert not d.manually_operated
    assert d.state == "OPENING"


def test_manual_move_end_is_reported_by_the_encoder(sp2_enc: Door) -> None:
    """While the manual latch is set the opener says nothing, so the encoder reports the stop."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    m = d.mark()
    d.steps(30, +1, 300).wait(12000)
    assert d.state == "STOPPED", d.trace(m)
    assert d.door_position == 0.3
    d.steps(70, +1, 150).wait(12000)
    assert d.state == "OPEN", d.trace(m)


def test_security_plus_has_no_wrong_direction_correction(sp2_enc: Door) -> None:
    """The opener reports its own direction, so the dry contact stop-and-retry is off."""
    d = sp2_enc.calibrated(at=50)
    d.received("STOPPED")
    m = d.mark()
    d.close().steps(4, +1, 300).wait(12000)
    assert not d.logs("Wrong direction", m), d.trace(m)
    assert "STOP" not in d.actions(m), d.trace(m)


def test_close_from_stopped_toggles_without_obstruction_sensor(sp2: Door) -> None:
    """#598: openers without obstruction sensors ignore CLOSE, so a Close at STOPPED is a TOGGLE."""
    sp2.received("STOPPED")
    sp2.close()
    assert sp2.actions() == ["TOGGLE"], sp2.trace()
    assert sp2.logs("Close using TOGGLE")


def test_close_from_stopped_with_obstruction_sensor(sp2: Door) -> None:
    sp2.obstruction_sensor()
    sp2.received("STOPPED")
    sp2.close()
    assert sp2.actions() == ["CLOSE"], sp2.trace()


def test_delayed_close_from_stopped_stays_a_toggle(sp2_delay: Door) -> None:
    """#598: the closing delay sends the action it held back, not a CLOSE the opener ignores."""
    sp2_delay.received("STOPPED").closing_delay(5)
    sp2_delay.close().wait(4999)
    assert sp2_delay.actions() == [], sp2_delay.trace()
    sp2_delay.wait(1)
    assert sp2_delay.actions() == ["TOGGLE"], sp2_delay.trace()


def test_closing_delay_holds_back_a_toggle_that_can_close(sp2_delay: Door) -> None:
    """A Toggle away from CLOSED may close the door, so it waits out the closing delay."""
    sp2_delay.received("OPEN").closing_delay(5)
    sp2_delay.toggle().wait(4999)
    assert sp2_delay.actions() == [], sp2_delay.trace()
    sp2_delay.wait(1)
    assert sp2_delay.actions() == ["TOGGLE"], sp2_delay.trace()


def test_closing_delay_does_not_hold_back_a_toggle_at_closed(sp2_delay: Door) -> None:
    """A Toggle at CLOSED opens the door: no delay."""
    sp2_delay.received("CLOSED").closing_delay(5)
    sp2_delay.toggle()
    assert sp2_delay.actions() == ["TOGGLE"], sp2_delay.trace()


def test_close_fallback_queries_a_door_still_closing(sp2: Door) -> None:
    """#701: a door slower than its closing duration is queried, not assumed CLOSED."""
    sp2.received("OPEN").durations(10, 10)
    sp2.close().received("CLOSING")
    m = sp2.mark()
    sp2.wait(11999)
    assert not sp2.since(m, "query_status"), sp2.trace(m)
    sp2.wait(1)
    assert len(sp2.since(m, "query_status")) == 1, sp2.trace(m)
    assert sp2.state == "CLOSING", sp2.trace(m)
    assert "CLOSED" not in sp2.states(m), sp2.trace(m)


def test_close_fallback_does_not_report_a_reversed_door_closed(sp2: Door) -> None:
    """#701: a close that reverses partway is queried at the deadline and stays OPENING."""
    sp2.received("OPEN").durations(10, 10)
    sp2.close().received("CLOSING").wait(6000).received("OPENING")
    m = sp2.mark()
    sp2.wait(7000)
    assert len(sp2.since(m, "query_status")) == 1, sp2.trace(m)
    assert sp2.state == "OPENING", sp2.trace(m)
    assert sp2.states(m) == [], sp2.trace(m)


def test_close_fallback_is_quiet_once_the_door_closed(sp2: Door) -> None:
    sp2.received("OPEN").durations(10, 10)
    m = sp2.mark()
    sp2.close().received("CLOSING").wait(9000).received("CLOSED").wait(10000)
    assert not sp2.since(m, "query_status"), sp2.trace(m)


def test_close_fallback_waits_out_the_closing_delay(sp2_delay: Door) -> None:
    """#701: the fallback deadline is closing delay + closing duration + 2 s after the Close."""
    sp2_delay.received("OPEN").durations(10, 10).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(5000).received("CLOSING").wait(11999)
    assert not sp2_delay.since(m, "query_status"), sp2_delay.trace(m)
    sp2_delay.wait(1)
    assert len(sp2_delay.since(m, "query_status")) == 1, sp2_delay.trace(m)
    assert sp2_delay.state == "CLOSING", sp2_delay.trace(m)


def test_open_fallback_queries_a_door_still_opening(sp2: Door) -> None:
    """#701: a door slower than its opening duration is queried, not assumed OPEN."""
    sp2.received("CLOSED").durations(10, 10)
    sp2.open().received("OPENING")
    m = sp2.mark()
    sp2.wait(11999)
    assert not sp2.since(m, "query_status"), sp2.trace(m)
    sp2.wait(1)
    assert len(sp2.since(m, "query_status")) == 1, sp2.trace(m)
    assert sp2.state == "OPENING", sp2.trace(m)
    assert "OPEN" not in sp2.states(m), sp2.trace(m)
