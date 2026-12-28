"""Security+ 2.0 boards, where the opener reports the door state and the encoder, if fitted,
adds position and manual-operation detection. Tests marked known_bug are cases main gets wrong,
written as the behaviour wanted."""

from __future__ import annotations

from collections.abc import Callable
import ctypes

import pytest

from .door import (
    CLOSE,
    OPEN,
    STATUS_QUERY_PACKET,
    STOP,
    TOGGLE,
    Door,
    press_packet,
    pressed,
    saved_calibration,
)

CLOSE_PRESS = press_packet(CLOSE)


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


def test_queued_close_expires_after_three_seconds(sp2: Door) -> None:
    """Security+ 2.0: the wait outlasts the 2.5 s a press's answer can take."""
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(3500).received("STOPPED")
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


def test_close_while_opening_is_sent_if_the_door_opens_instead(sp2: Door) -> None:
    """The STOP did not land before the door reached the open end: it is at rest, so close it."""
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    # Through door_close(): without an obstruction sensor the opener may ignore CLOSE, so TOGGLE
    assert sp2.actions(m) == ["STOP", "TOGGLE"], sp2.trace(m)


def test_close_while_opening_is_sent_as_close_with_an_obstruction_sensor(
    sp2: Door,
) -> None:
    """The door reached OPEN before the STOP acted, so the log does not say that it stopped."""
    sp2.obstruction_sensor().received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.close().wait(500).received("OPEN")
    assert sp2.actions(m) == ["STOP", "CLOSE"], sp2.trace(m)
    assert sp2.log_texts("sending CLOSE", m) == ["D Door came to rest, sending CLOSE"]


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


def test_position_move_just_over_a_second_still_goes_out(sp2: Door) -> None:
    """Only a move too short to land is skipped: 12 % of a 10 s door is 1.2 s, so it runs and its
    timer stops it.
    """
    sp2.durations(10, 10).received("CLOSED")
    m = sp2.mark()
    sp2.position(0.12).received("OPENING").wait(1500)
    assert sp2.actions(m) == ["OPEN", "STOP"], sp2.trace(m)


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


def test_encoder_end_before_the_opener_reports_it_is_not_shown(sp2_enc: Door) -> None:
    """The opener reported the move, so manual operation is not latched: the door the encoder
    shows stopped at the calibrated open end still reads OPENING until the opener reports OPEN."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    m = d.mark()
    d.received("OPENING").soft_stop_steps(100, +1).wait(12000)
    assert d.logs("Encoder stopped: step=100", m), d.trace(m)
    assert not d.manually_operated, d.trace(m)
    assert d.states(m) == ["OPENING"], d.trace(m)
    d.received("OPEN")
    assert d.states(m) == ["OPENING", "OPEN"], d.trace(m)


def test_manual_move_end_from_the_encoder_is_read_again(sp2_enc: Door) -> None:
    """The OPEN the encoder reports while the manual latch is set is not the opener's: its
    status is read 3 s later."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    d.steps(100, +1, 150)
    m = d.mark()
    d.wait(12000)
    assert d.state == "OPEN", d.trace(m)
    assert STATUS_QUERY_PACKET in d.transmits(m, codes=False), d.trace(m)


def test_encoder_end_is_not_read_after_an_opener_report(sp2_enc: Door) -> None:
    """A report from the opener before the read calls it off."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED")
    d.steps(100, +1, 150).wait(2100)
    assert d.state == "OPEN"
    assert d.timer_pending("confirm_state")
    m = d.mark()
    d.received("OPEN").wait(5000)
    assert STATUS_QUERY_PACKET not in d.transmits(m, codes=False), d.trace(m)


def test_end_recalculated_from_the_encoder_is_read_again(sp2_enc: Door) -> None:
    """A recalculation (the reverse switch) that shows CLOSED from the encoder count, over the
    opener's STOPPED, has the status read 3 s later."""
    d = sp2_enc.calibrated(at=0)
    d.received("STOPPED")
    m = d.mark()
    d.recalculate().wait(3300)
    assert d.state == "CLOSED", d.trace(m)
    assert STATUS_QUERY_PACKET in d.transmits(m, codes=False), d.trace(m)


def test_stopped_answering_the_read_of_an_encoder_closed_is_shown(
    sp2_enc: Door,
) -> None:
    """A CLOSED from the encoder count is not the opener's: the opener's STOPPED answering the
    read 3 s later is shown as it is, and a Close goes out. The opener reported a move since
    the boot, so its STOPPED is not one held over at the bottom."""
    d = sp2_enc.calibrated(at=0).obstruction_sensor()
    d.received("OPENING").received("STOPPED")
    d.recalculate().wait(3300)
    m = d.mark()
    d.received("STOPPED").wait(500)
    assert d.state == "STOPPED", d.trace(m)
    d.close().wait(1000)
    assert "CLOSE" in d.actions(m), d.trace(m)


def _stopped_shown_closed(sp2_enc: Door) -> Door:
    """At the bottom, the opener's STOPPED after its CLOSED is shown CLOSED."""
    d = sp2_enc.calibrated(at=0).obstruction_sensor()
    d.received("CLOSED").wait(1000).received("STOPPED").wait(1000)
    assert d.state == "CLOSED"
    return d


def test_trailing_step_after_closed_keeps_the_door_at_the_bottom(sp2_enc: Door) -> None:
    """A closing move ends with the opener's CLOSED, then one more step the same way as the door
    settles: a step of the move before the CLOSED is not the first of two. A quick Open then
    Close is answered STOPPED at the bottom, shown CLOSED, and sends no CLOSE."""
    d = sp2_enc.calibrated(at=20).obstruction_sensor()
    d.received("CLOSING").steps(20, -1, 150).received("CLOSED")
    d.wait(600).steps(1, -1).wait(500)
    m = d.mark()
    d.open().wait(80).close().wait(1450).received("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.state == "CLOSED"


def test_wobble_before_a_move_does_not_count_after_its_closed(sp2_enc: Door) -> None:
    """A one-step wobble at the bottom, a full move up and back down, then the step the door
    settles by after the opener's CLOSED: the wobble was before the CLOSED and is not the first
    of two. A quick Open then Close answered STOPPED at the bottom sends no CLOSE."""
    d = _stopped_shown_closed(sp2_enc)
    d.steps(1, +1).wait(5000)
    d.received("OPENING").steps(19, +1, 150).received("OPEN").wait(5000)
    d.received("CLOSING").steps(20, -1, 150).received("CLOSED")
    d.wait(600).steps(1, -1).wait(500)
    m = d.mark()
    d.open().wait(80).close().wait(1450).received("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.state == "CLOSED"


def test_step_drained_after_the_closed_and_a_settling_step_keep_the_bottom(
    sp2_enc: Door,
) -> None:
    """The loop reads the opener's CLOSED before the last step of the move, then the door
    settles one step more: the encoder is within a step of the closed end, so a quick Open then
    Close answered STOPPED at the bottom sends no CLOSE."""
    d = sp2_enc.calibrated(at=20).obstruction_sensor()
    d.received("CLOSING").steps(19, -1, 150).received("CLOSED")
    d.steps(1, -1).wait(600).steps(1, -1).wait(500)
    m = d.mark()
    d.open().wait(80).close().wait(1450).received("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.state == "CLOSED"


def test_two_steps_in_one_encoder_update_leave_the_bottom(sp2_enc: Door) -> None:
    """Steps are read every 100 ms: two in one update put the door two steps up, off the bottom,
    and a Close goes out."""
    d = _stopped_shown_closed(sp2_enc)
    d.steps(1, +2).wait(5000)
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [press_packet(CLOSE)], d.trace(m)


def test_lift_off_a_stopped_shown_closed_shows_stopped_and_toggles(
    sp2_enc: Door,
) -> None:
    """No obstruction sensor: lifted off the bottom, the door shows the opener's STOPPED again,
    and a Close goes out as its TOGGLE."""
    d = sp2_enc.calibrated(at=0)
    d.received("CLOSED").wait(1000).received("STOPPED").wait(1000)
    assert d.state == "CLOSED"
    d.steps(3, +1, 150).wait(5000)
    assert d.state == "STOPPED"
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [press_packet(TOGGLE)], d.trace(m)


@pytest.mark.parametrize("gap", [300, 790])
def test_move_to_a_position_from_a_stopped_shown_closed_stops_there(
    sp2_enc: Door, gap: int
) -> None:
    """The count rests one step below the closed end. With slow first steps OPENING is shown before
    the door is off the bottom; the old STOPPED must not come back then and drop the stop."""
    d = sp2_enc.calibrated(closed=1, opened=41, at=0).durations(40 * gap / 1000, 13)
    d.received("CLOSED").received("STOPPED").wait(8000)
    m = d.mark()
    d.position(0.5).wait(700)
    for _ in range(25):
        d.steps(1, +1).wait(gap)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.states(m)[-1] == "OPENING", d.trace(m)


@pytest.mark.parametrize("gap", [300, 790])
def test_move_to_a_position_before_the_direction_is_learned_stops_there(
    sp2_enc: Door, gap: int
) -> None:
    """The count is at the closed end. Without a direction it takes more steps to be off the
    bottom, so OPENING is shown first at any speed."""
    d = sp2_enc.load(0, 40, 0, True, True).durations(40 * gap / 1000, 13)
    d.received("CLOSED").received("STOPPED").wait(8000)
    m = d.mark()
    d.position(0.5).wait(700).steps(4, +1, gap).received("OPENING")
    d.steps(20, +1, gap)
    assert d.states(m) == ["OPENING"], d.trace(m)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)


def test_move_to_a_position_behind_a_repeated_closing_stops_there(
    sp2_enc: Door,
) -> None:
    """The opener goes on reporting CLOSING after its STOPPED, and into the move."""
    d = sp2_enc.load(0, 40, 0, True, True).durations(12, 13)
    d.received("CLOSED").received("STOPPED").wait(8000).received("CLOSING").wait(1000)
    m = d.mark()
    d.position(0.5).wait(700)
    for _ in range(3):
        d.steps(1, +1).wait(300).received("CLOSING")
    d.steps(1, +1).wait(300).received("OPENING").steps(20, +1)
    assert d.states(m) == ["OPENING"], d.trace(m)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)


def test_an_old_stopped_does_not_interrupt_a_shown_opening(sp2_enc: Door) -> None:
    d = sp2_enc.calibrated(closed=1, opened=41, at=0)
    d.received("CLOSED").received("STOPPED").wait(8000)
    m = d.mark()
    for _ in range(6):
        d.steps(1, +1).wait(790)
    assert d.states(m) == ["OPENING"], d.trace(m)


def test_slow_lift_off_a_stopped_shown_closed_ends_stopped(sp2_enc: Door) -> None:
    """Lifted by hand so slowly that OPENING is shown first, and left just off the bottom."""
    d = sp2_enc.calibrated(closed=1, opened=41, at=0).obstruction_sensor()
    d.received("CLOSED").received("STOPPED").wait(8000)
    d.steps(3, +1, 790).wait(8000)
    assert d.state == "STOPPED"
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [press_packet(CLOSE)], d.trace(m)


def test_wobble_and_settling_step_keep_a_stopped_shown_closed(sp2_enc: Door) -> None:
    """A step up as the motor engages and a step back down as it settles: the door is still at
    the bottom, and a Close sends nothing."""
    d = _stopped_shown_closed(sp2_enc)
    d.steps(1, +1).wait(150).steps(1, -1).wait(5000)
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [], d.trace(m)


def test_stopped_with_the_encoder_off_the_bottom_is_shown_as_it_is(
    sp2_enc: Door,
) -> None:
    """The opener says CLOSED, but the calibrated count puts the door half open: its STOPPED is
    not taken for CLOSED."""
    d = sp2_enc.calibrated(at=50).obstruction_sensor()
    d.received("CLOSED").wait(1000).received("STOPPED").wait(1000)
    assert d.state == "STOPPED"


def test_uncalibrated_encoder_leaves_the_bottom_to_the_opener(sp2_enc: Door) -> None:
    """With no calibrated ends the count says nothing of the bottom: a STOPPED shown as CLOSED
    stays so through encoder steps, and a Close sends no CLOSE."""
    d = sp2_enc.obstruction_sensor()
    d.received("CLOSED").wait(1000).received("STOPPED").wait(1000)
    d.steps(3, +1, 150).wait(5000)
    m = d.mark()
    d.close().wait(1000)
    assert press_packet(CLOSE) not in pressed(d, m), d.trace(m)


# A board booting with the bench kit's saved calibration: ends -2 and 117. Security+ 2.0 boards
# have no Encoder Reverse switch: the direction is the one learned and saved with the calibration,
# the closed end the minimum, or reversed, the maximum
BOOT_MIN, BOOT_MAX = -2, 117


def _boot(sp2_enc: Door, count: int, reverse: bool | None) -> Door:
    """Boot with both ends saved and the count at `count`; the opener answers STOPPED."""
    d = sp2_enc.load(BOOT_MIN, BOOT_MAX, count, True, True, reverse=reverse)
    return d.obstruction_sensor().sp2_status("STOPPED").wait(1000)


@pytest.mark.parametrize(
    ("reverse", "count"),
    [
        pytest.param(False, BOOT_MIN, id="at_min"),
        pytest.param(False, BOOT_MIN + 1, id="a_step_above_min"),
        pytest.param(True, BOOT_MAX, id="reverse_at_max"),
        pytest.param(True, BOOT_MAX - 1, id="reverse_a_step_below_max"),
    ],
)
def test_boot_at_the_closed_end_with_the_direction_saved_holds_the_close(
    sp2_enc: Door, reverse: bool, count: int
) -> None:
    """A restart with the opener still answering STOPPED at the bottom: the saved count is within
    a step of the saved closed end, so the STOPPED is shown CLOSED, and an Open then Close 80 ms
    sends no CLOSE."""
    d = _boot(sp2_enc, count, reverse)
    assert d.state == "CLOSED"
    m = d.mark()
    d.open().wait(80).close().wait(1440).sp2_status("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.state == "CLOSED"


@pytest.mark.parametrize(
    ("reverse", "count"),
    [
        pytest.param(False, BOOT_MIN + 2, id="two_steps_above_min"),
        pytest.param(True, BOOT_MAX - 2, id="reverse_two_steps_below_max"),
        pytest.param(True, BOOT_MIN, id="reverse_at_the_open_end"),
        pytest.param(False, BOOT_MAX, id="at_the_open_end"),
    ],
)
def test_boot_off_the_closed_end_with_the_direction_saved_shows_stopped(
    sp2_enc: Door, reverse: bool, count: int
) -> None:
    d = _boot(sp2_enc, count, reverse)
    assert d.state == "STOPPED"
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [CLOSE_PRESS], d.trace(m)


@pytest.mark.parametrize("count", [BOOT_MIN, BOOT_MAX], ids=["at_min", "at_max"])
def test_boot_with_no_direction_saved_shows_stopped(sp2_enc: Door, count: int) -> None:
    """A calibration saved before the direction was: which end is closed is a guess until the
    next move, so the STOPPED is shown as it is at either end, as before."""
    d = _boot(sp2_enc, count, None)
    assert d.state == "STOPPED"
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == [CLOSE_PRESS], d.trace(m)


@pytest.mark.parametrize(
    ("min_cal", "max_cal"), [(False, False), (True, False), (False, True)]
)
def test_boot_without_both_ends_calibrated_shows_stopped(
    sp2_enc: Door, min_cal: bool, max_cal: bool
) -> None:
    """Without both ends the count says nothing of the bottom: the STOPPED is shown as it is."""
    d = sp2_enc.load(BOOT_MIN, BOOT_MAX, BOOT_MIN, min_cal, max_cal, reverse=False)
    d.obstruction_sensor().sp2_status("STOPPED").wait(1000)
    assert d.state == "STOPPED"


@pytest.mark.parametrize(
    ("reverse", "closed", "opening"),
    [
        pytest.param(False, BOOT_MIN, +1, id="normal"),
        pytest.param(True, BOOT_MAX, -1, id="reverse"),
    ],
)
def test_learned_direction_is_saved_and_restored_at_boot(  # noqa: PLR0913
    sp2_enc: Door,
    door_lib: Callable[[str], ctypes.CDLL],
    reverse: bool,
    closed: int,
    opening: int,
) -> None:
    """An old calibration: the first move the opener reports teaches the direction, flipped or
    not, and it is saved with the calibration. After a restart at the closed end the opener's
    STOPPED is shown CLOSED and a quick Open then Close sends no CLOSE."""
    d = sp2_enc.load(BOOT_MIN, BOOT_MAX, closed, True, True)
    m = d.mark()
    d.steps(2, opening, 150).sp2_status("OPENING").steps(10, opening, 150).wait(1000)
    minimum, maximum, _, min_cal, max_cal = saved_calibration(d.since(m, "save")[-1])
    rebooted = Door(door_lib("secplus2_enc"))
    try:
        rebooted.load_saved(minimum, maximum, closed, min_cal, max_cal)
        rebooted.obstruction_sensor().sp2_status("STOPPED").wait(1000)
        assert rebooted.reversed == reverse
        assert rebooted.state == "CLOSED"
        m = rebooted.mark()
        rebooted.open().wait(80).close().wait(1440).sp2_status("STOPPED").wait(3000)
        assert pressed(rebooted, m) == [press_packet(OPEN), press_packet(STOP)]
    finally:
        rebooted.close_handle()


@pytest.mark.parametrize(
    ("count", "settle"),
    [pytest.param(BOOT_MIN, -1, id="at_min"), pytest.param(BOOT_MAX, +1, id="at_max")],
)
def test_no_direction_known_leaves_the_bottom_to_the_opener(
    sp2_enc: Door, count: int, settle: int
) -> None:
    """With no direction saved and no move reported since the boot, the count does not say
    which end is closed: after the opener's CLOSED, steps do not take the door off the bottom
    whichever way it is wired, and a quick Open then Close answered STOPPED sends no CLOSE."""
    d = sp2_enc.load(BOOT_MIN, BOOT_MAX, count - 2 * settle, True, True)
    d.obstruction_sensor().sp2_status("CLOSED").wait(300)
    d.steps(1, settle).wait(500).steps(1, settle).wait(800)
    m = d.mark()
    d.open().wait(80).close().wait(1450).sp2_status("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)


@pytest.mark.parametrize(
    ("reverse", "direction"),
    [pytest.param(False, -1, id="normal"), pytest.param(True, +1, id="reverse")],
)
def test_closed_above_the_end_then_settling_steps_keep_the_bottom(
    sp2_enc: Door, reverse: bool, direction: int
) -> None:
    """The opener says CLOSED with the count 3 steps short of the closed end, then the door
    settles the rest of the way in the soft stop, 300, 500 and 800 ms apart: steps toward the
    closed end do not take the door off the bottom. A quick Open then Close answered STOPPED
    sends no CLOSE."""
    start = 80 if reverse else 20
    d = sp2_enc.calibrated(at=start, reverse=reverse).obstruction_sensor()
    d.received("CLOSING").steps(17, direction, 150).received("CLOSED")
    d.wait(300).steps(1, direction).wait(500).steps(1, direction).wait(800)
    d.steps(1, direction).wait(500)
    m = d.mark()
    d.open().wait(80).close().wait(1450).received("STOPPED").wait(3000)
    assert pressed(d, m) == [press_packet(OPEN), press_packet(STOP)], d.trace(m)
    assert d.state == "CLOSED"


def test_reverse_switch_write_keeps_a_stopped_shown_closed(sp2_enc: Door) -> None:
    """A recalculation moves nothing: the opener still answers STOPPED at the bottom, and a
    Close there would open the door."""
    d = _stopped_shown_closed(sp2_enc)
    d.recalculate().wait(1000)
    m = d.mark()
    d.close().wait(1000)
    assert d.transmits(m) == [], d.trace(m)


@pytest.mark.parametrize(
    ("steps", "expected"),
    [(1, []), (2, [CLOSE_PRESS]), (30, [CLOSE_PRESS])],
    ids=["one_step_wobble", "two_steps", "manual_lift"],
)
def test_encoder_travel_off_the_bottom_lets_the_close_out(
    sp2_enc: Door, steps: int, expected: list[str]
) -> None:
    """Two steps the same way are travel: the door left the bottom, and a Close goes out. One
    step is a wobble at the end (the motor engaging), and the STOPPED still shows CLOSED."""
    d = _stopped_shown_closed(sp2_enc)
    d.steps(steps, +1, 150).wait(5000)
    m = d.mark()
    d.close().wait(1000)
    assert pressed(d, m) == expected, d.trace(m)


def test_encoder_recalculation_does_not_answer_a_press(sp2_enc: Door) -> None:
    """An OPEN recalculated from the encoder count (the reverse switch) inside an Open's answer
    window is not the opener's answer: a Close then still stops the Open first."""
    d = sp2_enc.calibrated(at=100).obstruction_sensor()
    d.received("STOPPED").wait(1000)
    m = d.mark()
    d.open().wait(300).recalculate().wait(100).close().wait(300)
    assert pressed(d, m) == [
        press_packet(OPEN),
        press_packet(STOP),
    ], d.trace(m)


def test_open_replacing_an_unsent_position_stop_still_snaps_the_end(
    sp2_enc: Door,
) -> None:
    """A move to 50% times its STOP on a busy line, and an Open calls off the unsent STOP: the
    door runs to the top, and the end it reaches snaps the OPEN boundary as any full move does."""
    d = sp2_enc.calibrated(at=0).obstruction_sensor().durations(20, 20)
    d.received("CLOSED").wait(1000)
    d.position(0.5).wait(300).received("OPENING")
    d.steps(48, +1, 200).line_busy().wait(1000)
    d.open().free_line(100)
    m = d.mark()
    d.steps(52, +1, 200).received("OPEN").wait(12000)
    assert d.log_texts("OPEN boundary", m) == [
        "I Encoder: OPEN boundary snapped to 100 (min=0 max=100)"
    ], d.trace(m)
    assert d.state == "OPEN"


def test_security_plus_has_no_wrong_direction_correction(sp2_enc: Door) -> None:
    """The opener reports its own direction, so the dry contact stop-and-retry is off."""
    d = sp2_enc.calibrated(at=50)
    d.received("STOPPED")
    m = d.mark()
    d.close().steps(4, +1, 300).wait(12000)
    assert not d.logs("Wrong direction", m), d.trace(m)
    assert "STOP" not in d.actions(m), d.trace(m)


# By travel direction: the state while moving, and the end it reaches
DOOR_STATES = {+1: ("OPENING", "OPEN"), -1: ("CLOSING", "CLOSED")}


@pytest.mark.parametrize(
    ("start", "direction", "presses", "queued"),
    [
        # A Close while opening queues its STOP first; the Open calls it off
        pytest.param(0, +1, ("close", "open"), ["STOP"], id="close_replaced_by_open"),
        # An Open while closing reverses the door; the Close calls it off
        pytest.param(100, -1, ("open", "close"), ["OPEN"], id="open_replaced_by_close"),
        pytest.param(100, -1, ("stop", "close"), ["STOP"], id="stop_replaced_by_close"),
        pytest.param(
            100,
            -1,
            ("open", "close", "open", "close"),
            ["OPEN", "OPEN"],
            id="open_and_close_twice",
        ),
        pytest.param(
            100, -1, ("toggle", "toggle"), ["TOGGLE"], id="toggle_calls_off_a_toggle"
        ),
    ],
)
def test_press_called_off_unsent_sends_nothing_extra(
    sp2_enc: Door,
    start: int,
    direction: int,
    presses: tuple[str, ...],
    queued: list[str],
) -> None:
    """A press out of the end starts the door; while it moves, presses wait on a busy line (a
    collision: another device talking), 150 ms apart, each replacing the one before it (the last
    press wins), until the line frees. The door steps every 150 ms, 100 steps in all, the last six
    slowing into the end (soft stop). A called-off press leaves its direction behind, but the
    wrong-direction stop-and-retry that reads it is dry contact only (#836 is the dry contact
    case): on Security+ 2.0 a cancelled press sends nothing extra, and the door runs to the end
    with its calibration kept."""
    d = sp2_enc.calibrated(at=start).obstruction_sensor()
    at_rest, moving, end = d.state, *DOOR_STATES[direction]
    d.sp2_status(at_rest).wait(1000)
    getattr(d, presses[-1])().wait(400)
    d.sp2_status(moving).steps(20, direction, 150)
    m = d.mark()
    d.line_busy()
    for press in presses:
        getattr(d, press)().steps(1, direction).wait(150)
    # The presses that reached the queue on the busy line, each called off by the next
    assert d.actions(m) == queued, d.trace(m)
    d.free_line(150).soft_stop_steps(80 - len(presses), direction)
    d.sp2_status(end).wait(8000)
    assert pressed(d, m) == [], d.trace(m)
    assert not d.logs("Wrong direction", m), d.trace(m)
    assert d.state == end, d.trace(m)
    assert d.calibration[:2] == (0, 100), d.trace(m)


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


def test_the_status_query_is_timed_from_when_a_waiting_close_goes_out(
    sp2: Door,
) -> None:
    """The line is busy for 3 s. The query for the move's end is due 12 s after the Close goes
    out, behind the one for the unanswered press."""
    sp2.received("OPEN").durations(10, 10)
    m = sp2.mark()
    sp2.line_busy().close().wait(3000).free_line(14_000)
    sent = sp2.since(m, "tx")[0].t
    assert sp2.since(m, "query_status")[-1].t - sent == 12_000, sp2.trace(m)


def test_security_plus_1_arms_no_status_query(sp1: Door) -> None:
    """Only Security+ 2.0 reads the status when a move's end is not reported."""
    sp1.received("OPEN").durations(10, 10)
    m = sp1.mark()
    sp1.close().received("CLOSING").wait(60_000)
    assert not sp1.since(m, "query_status"), sp1.trace(m)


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
    sp2.open().wait(300).received("OPENING")
    m = sp2.mark()
    sp2.wait(11999)
    assert not sp2.since(m, "query_status"), sp2.trace(m)
    sp2.wait(1)
    assert len(sp2.since(m, "query_status")) == 1, sp2.trace(m)
    assert sp2.state == "OPENING", sp2.trace(m)
    assert "OPEN" not in sp2.states(m), sp2.trace(m)


def test_open_fallback_is_kept_through_a_reversal(sp2: Door) -> None:
    """#701: an open that reverses partway keeps the query its Open armed and stays CLOSING."""
    sp2.received("CLOSED").durations(10, 10)
    sp2.open().received("OPENING").wait(6000).received("CLOSING")
    m = sp2.mark()
    sp2.wait(7000)
    assert len(sp2.since(m, "query_status")) == 1, sp2.trace(m)
    assert sp2.state == "CLOSING", sp2.trace(m)
    assert sp2.states(m) == [], sp2.trace(m)


def test_stop_sends_stop_in_both_directions(sp2: Door) -> None:
    """#16: Stop sends the STOP action, not a TOGGLE, so a closing door stops instead of reversing."""
    sp2.received("CLOSED").open().received("OPENING")
    m = sp2.mark()
    sp2.stop()
    assert sp2.actions(m) == ["STOP"], sp2.trace(m)
    sp2.received("STOPPED").wait(3000).received("OPEN")
    sp2.close().received("CLOSING")
    m = sp2.mark()
    sp2.stop()
    assert sp2.actions(m) == ["STOP"], sp2.trace(m)


def test_position_close_is_timed_by_the_closing_duration(sp2: Door) -> None:
    """#20: a move down to a position runs for closing duration x distance, then STOP."""
    sp2.durations(10, 20).received("OPEN")
    m = sp2.mark()
    sp2.position(0.5)
    assert sp2.logs("Moving to position 0.50 in 10.0s", m), sp2.trace(m)
    sp2.received("CLOSING").wait(9999)
    assert sp2.actions(m) == ["CLOSE"], sp2.trace(m)
    sp2.wait(1)
    assert sp2.actions(m) == ["CLOSE", "STOP"], sp2.trace(m)


def test_position_needs_the_duration_of_its_direction(sp2: Door) -> None:
    """#21: a known opening duration does not time a move down with an unknown closing one."""
    sp2.durations(10, 0).received("OPEN")
    m = sp2.mark()
    sp2.position(0.5)
    assert sp2.actions(m) == [], sp2.trace(m)
    assert sp2.logs("I don't know duration", m)


def test_learns_closing_duration(sp2: Door) -> None:
    """#20: a full close from OPEN to CLOSED learns the closing duration; CLOSED is position 0."""
    sp2.received("OPEN").received("CLOSING").wait(14000).received("CLOSED")
    assert sp2.duration(closing=True) == 14.0
    assert sp2.duration() == 0
    assert sp2.door_position == 0.0


def test_known_durations_are_not_relearned(sp2: Door) -> None:
    """#34: a duration already known is kept; a slower or faster full move does not change it."""
    sp2.durations(10, 10).received("CLOSED")
    sp2.received("OPENING").wait(15000).received("OPEN")
    sp2.received("CLOSING").wait(6000).received("CLOSED")
    assert sp2.duration() == 10
    assert sp2.duration(closing=True) == 10


def test_move_with_a_stop_learns_no_duration(sp2: Door) -> None:
    """#34: a move interrupted by a stop is not a full move and teaches no duration."""
    sp2.received("CLOSED").received("OPENING").wait(4000).received("STOPPED")
    sp2.wait(5000).received("OPENING").wait(8000).received("OPEN")
    assert sp2.duration() == 0
    sp2.received("CLOSING").wait(3000).received("STOPPED")
    sp2.wait(5000).received("CLOSING").wait(9000).received("CLOSED")
    assert sp2.duration(closing=True) == 0


def test_position_estimate_starts_when_the_opener_reports_motion(sp2: Door) -> None:
    """#61: the estimate runs from the opener's OPENING report, not from the command."""
    sp2.durations(10, 10).received("CLOSED")
    sp2.open().wait(3000)
    assert sp2.door_position == 0.0
    sp2.received("OPENING").wait(2000)
    assert sp2.door_position == 0.2


def test_reversal_without_a_stop_rebases_the_estimate(sp2: Door) -> None:
    """#61: OPENING straight to CLOSING takes the position at the reversal and counts down from it."""
    sp2.durations(10, 10).received("CLOSED").received("OPENING").wait(4250)
    sp2.received("CLOSING")
    assert sp2.door_position == 0.425
    sp2.wait(2000)
    assert sp2.door_position == 0.225


def test_reversal_while_closing_rebases_the_estimate(sp2: Door) -> None:
    """#61: CLOSING straight to OPENING takes the position at the reversal and counts up from it."""
    sp2.durations(10, 10).received("OPEN").received("CLOSING").wait(4250)
    sp2.received("OPENING")
    assert sp2.door_position == 0.575
    sp2.wait(2000)
    assert sp2.door_position == 0.775


@pytest.mark.parametrize(
    ("ignored", "moves", "shown"),
    [(0.9, "CLOSING", 0.3), (0.1, "OPENING", 0.7)],
    ids=["up_then_close", "down_then_open"],
)
def test_a_move_after_an_ignored_one_shows_its_own_direction(
    sp2: Door, ignored: float, moves: str, shown: float
) -> None:
    sp2.durations(10, 10).received("STOPPED")  # position not known: guesses 0.5
    sp2.position(ignored).wait(20_000)  # the opener ignores it
    sp2.received(moves).wait(2000)  # from the wall
    assert sp2.door_position == pytest.approx(shown), sp2.trace()


@pytest.mark.parametrize(("moves", "end"), [("OPENING", 1.0), ("CLOSING", 0.0)])
def test_the_estimate_stops_at_the_end_the_door_moves_to(
    sp2: Door, moves: str, end: float
) -> None:
    """The report of the end can come late or not at all."""
    sp2.durations(10, 10).received("STOPPED")
    sp2.received(moves).wait(5600)
    assert sp2.door_position == end, sp2.trace()
    assert not sp2.timer_pending("position_sync"), sp2.trace()


def test_the_estimate_pauses_while_the_door_state_is_not_known(sp2: Door) -> None:
    """A STATUS with an undefined door state, in the middle of a move."""
    sp2.durations(10, 10).received("STOPPED").received("OPENING").wait(2000)
    assert sp2.door_position == pytest.approx(0.7), sp2.trace()
    sp2.received("UNKNOWN").wait(1000)
    assert not sp2.timer_pending("position_sync"), sp2.trace()
    assert sp2.door_position == pytest.approx(0.7), sp2.trace()
    sp2.received("OPENING").wait(1000)
    assert sp2.door_position == pytest.approx(0.8), sp2.trace()


def test_stop_at_an_unknown_position_guesses_half(sp2: Door) -> None:
    """#61: a STOPPED report with no position known publishes the best guess, 0.5."""
    sp2.received("STOPPED")
    assert sp2.door_position == 0.5


def test_open_while_closing_is_sent(sp2: Door) -> None:
    """#64: Open is only skipped while the door opens; a closing door gets the OPEN."""
    sp2.received("OPEN").close().received("CLOSING")
    m = sp2.mark()
    sp2.open()
    assert sp2.actions(m) == ["OPEN"], sp2.trace(m)


def test_open_with_unknown_duration_waits_for_the_opener(sp2: Door) -> None:
    """#194: with no opening duration there is no status deadline, so a long first open
    is not cut short and its real duration is learned."""
    sp2.received("CLOSED")
    m = sp2.mark()
    sp2.open()
    assert not sp2.timer_pending("query_state"), sp2.trace(m)
    sp2.wait(300).received("OPENING").wait(20000)
    assert not sp2.since(m, "query_status"), sp2.trace(m)
    assert sp2.state == "OPENING"
    sp2.received("OPEN")
    assert sp2.duration() == 20.0


def test_close_with_unknown_duration_waits_for_the_opener(sp2: Door) -> None:
    """#194: the same for a first close with no closing duration."""
    sp2.received("OPEN")
    m = sp2.mark()
    sp2.close()
    assert not sp2.timer_pending("query_state"), sp2.trace(m)
    sp2.received("CLOSING").wait(18000)
    assert not sp2.since(m, "query_status"), sp2.trace(m)
    assert sp2.state == "CLOSING"
    sp2.received("CLOSED")
    assert sp2.duration(closing=True) == 18.0


def test_close_at_closed_without_obstruction_sensor_sends_nothing(sp2: Door) -> None:
    """#298: the TOGGLE fallback is only for a door at OPEN or STOPPED; at CLOSED a toggle would
    open it."""
    sp2.received("CLOSED")
    sp2.close()
    assert sp2.actions() == [], sp2.trace()


def test_close_before_any_status_without_obstruction_sensor_sends_nothing(
    sp2: Door,
) -> None:
    """#298: with the state still UNKNOWN the door may be closed, so no TOGGLE is sent."""
    sp2.close()
    assert sp2.actions() == [], sp2.trace()


def test_close_with_obstruction_sensor_sends_close_in_any_rest_state(sp2: Door) -> None:
    """#298: once a sensor is detected the opener obeys CLOSE, so Close is always a CLOSE."""
    sp2.obstruction_sensor()
    sp2.close()
    sp2.sp2_status("CLOSED").close()
    assert sp2.actions() == ["CLOSE", "CLOSE"], sp2.trace()


def test_close_while_closing_sends_nothing(sp2: Door) -> None:
    """#298: a door already closing needs no command; a TOGGLE would stop it."""
    sp2.received("OPEN").received("CLOSING")
    sp2.close().wait(3000)
    assert sp2.actions() == [], sp2.trace()


def test_wall_started_move_queries_the_status_if_the_end_is_not_reported(
    sp2: Door,
) -> None:
    """#699: a close started from the wall button, whose CLOSED report is lost, must be queried
    once the move should be over, as an Open or Close from ratgdo is; otherwise the door reads
    CLOSING until the next state change.
    """
    sp2.received("OPEN").durations(10, 10)
    m = sp2.mark()
    sp2.received("CLOSING").wait(60_000)
    assert sp2.since(m, "query_status"), sp2.trace(m)


def test_wall_started_open_queries_the_status_if_the_end_is_not_reported(
    sp2: Door,
) -> None:
    """#699: the same for an open started from the wall button whose OPEN report is lost."""
    sp2.received("CLOSED").durations(10, 10)
    m = sp2.mark()
    sp2.received("OPENING").wait(60_000)
    assert sp2.since(m, "query_status"), sp2.trace(m)


def test_the_press_of_a_position_move_arms_no_read(sp2: Door) -> None:
    """The door is meant to stop on the way: there is no end to wait for."""
    sp2.durations(10, 10).received("CLOSED")
    m = sp2.mark()
    sp2.position(0.5).wait(200)
    assert sp2.actions(m) == ["OPEN"], sp2.trace(m)
    assert not sp2.timer_pending("query_state"), sp2.trace(m)


def test_a_stop_calls_off_the_read_at_the_moves_end(sp2: Door) -> None:
    sp2.durations(10, 10).received("CLOSED").received("OPENING").wait(3000)
    m = sp2.mark()
    sp2.received("STOPPED").wait(60000)
    assert sp2.timer_runs("query_state", m) == [], sp2.trace(m)


def test_a_wall_close_from_open_moves_the_read_an_open_armed(sp2: Door) -> None:
    """An Open at OPEN reads the status 4 s later. A close from there has its own end to wait for."""
    sp2.durations(10, 10).received("OPEN").open().wait(500)
    m, t0 = sp2.mark(), sp2.now
    sp2.received("CLOSING").wait(60000)
    assert sp2.timer_runs("query_state", m, t0) == [12000], sp2.trace(m)


def test_a_wall_close_from_closed_arms_the_read_after_a_stop(sp2: Door) -> None:
    """The stop called off the read, so none is left for the close to keep."""
    sp2.durations(10, 10).received("CLOSED").received("OPENING").wait(1000)
    sp2.received("STOPPED").received("CLOSED")
    m, t0 = sp2.mark(), sp2.now
    sp2.received("CLOSING").wait(60000)
    assert sp2.timer_runs("query_state", m, t0) == [12000], sp2.trace(m)


def test_wall_started_move_that_reports_its_end_sends_no_query(sp2: Door) -> None:
    """A move from the wall or a remote that reports its end needs no status query."""
    sp2.received("OPEN").durations(10, 10)
    m = sp2.mark()
    sp2.received("CLOSING").wait(9000).received("CLOSED").wait(60_000)
    sp2.received("OPENING").wait(9000).received("OPEN").wait(60_000)
    assert not sp2.since(m, "query_status"), sp2.trace(m)


def test_stop_held_by_a_busy_line_during_calibration_learns_no_end(
    sp2_enc: Door,
) -> None:
    """The STOP goes out 3 s after the press: where the door stops on it is no end."""
    d = sp2_enc.load(0, 0, 0, False, False)
    d.sp2_status("CLOSING").line_busy()
    m = d.mark()
    d.steps(3, -1, 300).stop().steps(10, -1, 300).free_line(100).steps(1, -1).wait(
        12000
    )
    assert d.actions(m) == ["STOP"], d.trace(m)
    assert d.calibration[3] is False, d.trace(m)


@pytest.mark.parametrize(
    ("reverse", "at", "away", "end"),
    [
        (False, 100, -1, "OPEN"),
        (True, 0, +1, "OPEN"),
        (False, 0, +1, "CLOSED"),
        (True, 100, -1, "CLOSED"),
    ],
    ids=["open", "open-reversed", "closed", "closed-reversed"],
)
def test_encoder_step_back_to_an_end_is_not_manual_operation(
    sp2_enc: Door, reverse: bool, at: int, away: int, end: str
) -> None:
    """After a boot no step gap is known, so a lone step's stopped watchdog waits 10 s. A door
    settling back to the end inside that wait, the opener still at that end, has not moved."""
    d = sp2_enc.calibrated(at=at, reverse=reverse)
    d.received(end)
    m = d.mark()
    d.steps(1, away).wait(6000).steps(1, -away).wait(12000)
    assert not d.manually_operated, d.trace(m)
    assert d.states(m) == [], d.trace(m)
    assert d.state == end


@pytest.mark.parametrize(
    "case",
    [
        (False, 100, -1, "OPEN", "CLOSING"),
        (True, 0, +1, "OPEN", "CLOSING"),
        (False, 0, +1, "CLOSED", "OPENING"),
        (True, 100, -1, "CLOSED", "OPENING"),
    ],
    ids=["open", "open-reversed", "closed", "closed-reversed"],
)
def test_encoder_two_lone_steps_from_an_end_are_manual_operation(
    sp2_enc: Door, case: tuple[bool, int, int, str, str]
) -> None:
    """Two steps the same way 6 s apart, with no report, are two steps from where the door sat:
    manual operation, latched at the second step. (reverse, count, step, end, state shown)"""
    reverse, at, away, end, leaving = case
    d = sp2_enc.calibrated(at=at, reverse=reverse)
    d.received(end)
    m = d.mark()
    d.steps(1, away).wait(6000)
    assert not d.manually_operated, d.trace(m)
    d.steps(1, away)
    assert d.manually_operated, d.trace(m)
    assert d.states(m) == [leaving], d.trace(m)


@pytest.mark.parametrize("protocol", ["sp1", "sp2"])
def test_security_plus_never_blocks_a_door_command(
    protocol: str, request: pytest.FixtureRequest
) -> None:
    """Only dry contact has a wall button that keeps ratgdo from sending one."""
    door = request.getfixturevalue(protocol)
    assert not door.lib.dc_door_command_blocked(door.h)
