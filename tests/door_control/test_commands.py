"""Door commands (cover open, close, stop, position and the toggle button) on dry contact boards.

Calibrated range 0 (CLOSED) to 100 (OPEN); durations, where set, are 10 s each way.
"""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import BEAM_SENSOR_OR_NONE, Door, set_up


def test_open_from_closed_sends_open(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open()
    assert dc.actions() == ["OPEN"]


def test_open_while_opening_sends_nothing(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.open().steps(4, +1, 300)
    assert dc.state == "OPENING"
    m = dc.mark()
    dc.open()
    assert dc.actions(m) == []


def test_open_at_open_is_ignored_by_the_protocol(dc: Door) -> None:
    dc.calibrated(at=100)
    dc.open()
    assert dc.actions() == []
    assert dc.logs("already fully open")


def test_close_without_obstruction_sensor_toggles(dc: Door) -> None:
    dc.calibrated(at=100)
    dc.close()
    assert dc.actions() == ["TOGGLE"]
    assert dc.logs("Close using TOGGLE")


def test_close_with_obstruction_sensor_sends_close(dc: Door) -> None:
    dc.obstruction_sensor()
    dc.calibrated(at=100)
    dc.close()
    assert dc.actions() == ["CLOSE"]


def test_stop_when_not_moving_sends_nothing(dc: Door) -> None:
    dc.calibrated(at=40)
    dc.stop()
    assert dc.actions() == []
    assert dc.logs("The door is not moving.")


def test_stop_while_moving(dc: Door) -> None:
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().wait(3000)
    assert dc.actions(m) == ["STOP"]
    assert dc.state == "STOPPED"


def test_toggle_always_sends_toggle(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.toggle()
    assert dc.actions() == ["TOGGLE"]


def test_close_while_opening_stops_first_then_closes(dc: Door) -> None:
    """The close waits behind the STOP; without an obstruction sensor seen it is a TOGGLE."""
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(2000)
    assert dc.actions(m) == ["STOP", "TOGGLE"], dc.trace(m)


def test_position_move_stops_on_the_timer(dc: Door) -> None:
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    dc.position(0.5)
    assert dc.logs("Moving to position 0.50 in 5.0s", m)
    dc.steps(17, +1, 300).wait(200)
    assert dc.actions(m) == ["OPEN", "STOP"]
    assert dc.since(m, "action")[-1].t == 1000 + 5000
    dc.wait(3000)
    assert dc.state == "STOPPED"


def test_position_stop_near_an_end_is_not_snapped(dc: Door) -> None:
    """A position timer stop is mid-travel by design, even within a step of an end."""
    dc.calibrated(at=100).durations(10, 10)
    m = dc.mark()
    dc.position(0.02)
    dc.steps(99, -1, 98).wait(3000)
    # A position move sends CLOSE itself, not through door_close(), so no toggle fallback
    assert dc.actions(m) == ["CLOSE", "STOP"]
    assert dc.state == "STOPPED"
    assert dc.calibration[:2] == (0, 100)


def test_position_without_durations_is_ignored(dc: Door) -> None:
    dc.calibrated(at=0)
    dc.position(0.5)
    assert dc.actions() == []
    assert dc.logs("I don't know duration")


def test_position_while_moving_stops_then_moves(dc: Door) -> None:
    dc.calibrated(at=0).durations(10, 10)
    dc.open().steps(30, +1, 100)
    m = dc.mark()
    dc.position(0.1).wait(2000)
    assert dc.actions(m)[0] == "STOP"
    assert dc.logs("Moving to position 0.10", m), dc.trace(m)


def test_wrong_direction_is_stopped_and_retried(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(4, +1, 300)
    assert dc.logs("Wrong direction detected (wanted close, got opening)", m)
    dc.wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc.trace(m)


def test_correct_direction_is_left_alone(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(4, -1, 300).wait(3000)
    assert dc.actions(m) == ["TOGGLE"]
    assert not dc.logs("Wrong direction", m)


def test_stopped_watchdog_is_rearmed_by_every_step(dc: Door) -> None:
    dc.calibrated(at=50)
    # 1.9 s apart: a watchdog armed only by the first step (2 s on main) fires before the check
    dc.steps(1, +1).wait(1900).steps(1, +1).wait(1900)
    assert dc.timer_pending("encoder_stopped")
    dc.wait(12000)
    assert not dc.timer_pending("encoder_stopped")


def test_closing_delay_holds_the_close_back(dc_delay: Door) -> None:
    d = dc_delay.calibrated(at=100)
    d.closing_delay(5)
    d.close()
    assert d.actions() == []
    d.wait(4999)
    assert d.actions() == []
    d.wait(1)
    assert d.actions() == ["TOGGLE"]


def close_held_back(d: Door) -> int:
    """A Close of the open door with a 5 s closing delay, 20 steps from the closed end. Returns the
    mark before it."""
    d.calibrated(opened=20, at=20).closing_delay(5)
    m = d.mark()
    d.close().wait(1000)
    return m


def test_held_back_close_is_dropped_once_the_door_closed(dc_delay: Door) -> None:
    """Closed from a remote during the delay: a press would open the door again."""
    m = close_held_back(dc_delay)
    dc_delay.steps(20, -1, 100).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


@BEAM_SENSOR_OR_NONE
def test_held_back_close_is_dropped_while_the_door_closes(
    dc_delay: Door, fit: Callable[[Door], Door]
) -> None:
    """A press would stop the door partway."""
    m = close_held_back(fit(dc_delay))
    dc_delay.steps(20, -1, 500).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_is_dropped_in_the_soft_stop(dc_delay: Door) -> None:
    """The delay ends in the last, 2.6 s gap between two steps, just above the closed end."""
    dc_delay.calibrated(opened=20, at=20).closing_delay(9)
    m = dc_delay.mark()
    dc_delay.close().wait(1000).soft_stop_steps(20, -1).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_is_dropped_as_the_door_starts_to_close(dc_delay: Door) -> None:
    """The delay ends between the second step and the third, before the door reads CLOSING."""
    m = close_held_back(dc_delay)
    dc_delay.wait(3650).steps(20, -1, 300).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_is_dropped_once_the_door_opens(dc_delay: Door) -> None:
    """Opened from a remote during the delay: the one button would stop the door partway."""
    dc_delay.calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.close().wait(3500).steps(50, +1, 150).wait(5000)
    set_up(dc_delay, dc_delay.states(m)[:1] == ["OPENING"])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_held_back_close_after_a_missed_one_is_dropped_once_the_door_opens(
    dc_delay: Door,
) -> None:
    """The opener missed the first Close, and a remote opens the door during the delay of the second:
    not the wrong way for a Close that has not gone out."""
    dc_delay.calibrated(at=50).closing_delay(5)
    dc_delay.close().wait(8000)
    set_up(dc_delay, dc_delay.actions() == ["TOGGLE"])
    m = dc_delay.mark()
    dc_delay.close().wait(2000).steps(50, +1, 300).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_a_remotes_open_is_not_stopped_while_a_close_for_the_close_output_is_held_back(
    dc_delay: Door,
) -> None:
    """The opener missed the first Close: the door a remote opens goes on until the second one goes out."""
    dc_delay.discrete_pins().calibrated(at=50).closing_delay(5)
    dc_delay.close().wait(8000)
    set_up(dc_delay, dc_delay.actions() == ["CLOSE"])
    m = dc_delay.mark()
    dc_delay.close().wait(2000).steps(9, +1, 300)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    dc_delay.wait(100).steps(20, -1, 300).wait(3000)
    assert dc_delay.actions(m) == ["CLOSE"], dc_delay.trace(m)


def test_held_back_close_is_dropped_for_a_door_that_opened_within_the_delay(
    dc_delay: Door,
) -> None:
    """A press would close it on whoever has just opened it."""
    dc_delay.calibrated(at=80).closing_delay(9)
    m = dc_delay.mark()
    dc_delay.close().wait(1000)
    set_up(dc_delay, dc_delay.timer_pending("door_action"))
    dc_delay.steps(20, +1, 150)
    assert not dc_delay.timer_pending("door_action")  # the warning ends at once
    dc_delay.wait(9000)
    set_up(dc_delay, dc_delay.states(m) == ["OPENING", "OPEN"])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_is_dropped_for_a_door_opened_and_stopped_within_the_delay(
    dc_delay: Door,
) -> None:
    dc_delay.calibrated(at=50).closing_delay(9)
    m = dc_delay.mark()
    dc_delay.close().wait(1000).steps(10, +1, 150).wait(9000)
    set_up(dc_delay, dc_delay.states(m) == ["OPENING", "STOPPED"])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_is_dropped_as_the_door_starts_to_open(dc_delay: Door) -> None:
    """Two steps up as the delay ends, still shown STOPPED."""
    dc_delay.calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.close().wait(4700).steps(2, +1, 200).wait(100)
    set_up(dc_delay, dc_delay.states(m) == [])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_move_down_is_dropped_once_the_door_opens(dc_delay: Door) -> None:
    """With the STOP it planned: the door goes on to the open end."""
    dc_delay.durations(10, 10).calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.position(0.2).wait(3500).steps(50, +1, 150).wait(9000)
    set_up(dc_delay, dc_delay.states(m)[:1] == ["OPENING"])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_held_back_close_at_closed_is_dropped_once_the_door_opens(
    dc_delay: Door,
) -> None:
    """Such as a nightly Close of a door that is closed already."""
    dc_delay.obstruction_sensor().calibrated(at=0).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.close().wait(3500).steps(50, +1, 150).wait(5000)
    set_up(dc_delay, dc_delay.states(m)[:1] == ["OPENING"])
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_after_a_stop_is_dropped_once_the_door_opens(
    dc_delay: Door,
) -> None:
    """A Close while the door opens stops it, and somebody opens it again during the delay."""
    dc_delay.calibrated(at=20).closing_delay(8)
    m = dc_delay.mark()
    dc_delay.open().steps(6, +1, 300).close().wait(5000).steps(74, +1, 150).wait(9000)
    set_up(dc_delay, dc_delay.states(m)[:3] == ["OPENING", "STOPPED", "OPENING"])
    assert dc_delay.actions(m) == ["OPEN", "STOP"], dc_delay.trace(m)


def test_held_back_close_goes_out_on_a_close_output_while_the_door_opens(
    dc_delay: Door,
) -> None:
    """That output turns the door."""
    dc_delay.discrete_pins().calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.close().wait(3500).steps(9, +1, 150)
    set_up(dc_delay, dc_delay.state == "OPENING")
    dc_delay.wait(200).steps(20, -1, 150)
    assert dc_delay.actions(m) == ["CLOSE"], dc_delay.trace(m)


def test_held_back_toggle_goes_out_while_the_door_opens(dc_delay: Door) -> None:
    """It stops the door, as a Toggle does."""
    dc_delay.calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.toggle().wait(3500).steps(9, +1, 150)
    set_up(dc_delay, dc_delay.state == "OPENING")
    dc_delay.wait(400)
    assert dc_delay.actions(m) == ["TOGGLE"], dc_delay.trace(m)


def test_held_back_close_goes_out_after_a_wobble_at_the_open_end(
    dc_delay: Door,
) -> None:
    """One step down as the delay ends is no closing door."""
    m = close_held_back(dc_delay)
    dc_delay.wait(3900).steps(1, -1).wait(200)
    assert dc_delay.actions(m) == ["TOGGLE"], dc_delay.trace(m)


def test_held_back_close_goes_out_after_a_missed_press_and_a_wobble(
    dc_delay: Door,
) -> None:
    """The opener missed the first Close, so the step that follows it is no closing door either."""
    m = close_held_back(dc_delay)
    dc_delay.wait(8000).close().wait(4900).steps(1, -1).wait(200)
    assert dc_delay.actions(m) == ["TOGGLE", "TOGGLE"], dc_delay.trace(m)


def test_dropped_close_does_not_turn_the_door_back_down(dc_delay: Door) -> None:
    """The door that closed from a remote is opened again: not the wrong way for a Close that never
    went out."""
    m = close_held_back(dc_delay)
    dc_delay.steps(12, -1, 500).wait(500).steps(12, +1, 500).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_move_down_is_dropped_while_the_door_closes(dc_delay: Door) -> None:
    """With the STOP it planned: the door goes on to the closed end."""
    dc_delay.durations(10, 10).calibrated(opened=20, at=20).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.position(0.5).wait(3000).steps(20, -1, 500).wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_after_a_stop_is_dropped_while_the_door_closes(
    dc_delay: Door,
) -> None:
    """A Close while the door opens stops it, and the delay then holds back the CLOSE."""
    dc_delay.calibrated(at=50).closing_delay(5)
    m = dc_delay.mark()
    dc_delay.open().steps(5, +1, 300).close().wait(4000).steps(20, -1, 300)
    assert dc_delay.actions(m) == ["OPEN", "STOP"], dc_delay.trace(m)


def test_held_back_close_goes_out_on_a_close_output_while_the_door_closes(
    dc_delay: Door,
) -> None:
    """That output can only close the door."""
    m = close_held_back(dc_delay.discrete_pins())
    dc_delay.steps(20, -1, 500).wait(5000)
    assert dc_delay.actions(m) == ["CLOSE"], dc_delay.trace(m)
    assert dc_delay.state == "CLOSED", dc_delay.trace(m)


def test_held_back_close_is_dropped_for_a_door_closed_and_opened_again(
    dc_delay: Door,
) -> None:
    dc_delay.calibrated(opened=20, at=20).closing_delay(20)
    m = dc_delay.mark()
    dc_delay.close().steps(10, -1, 200).wait(4000)
    dc_delay.steps(10, +1, 200).wait(10000)
    set_up(dc_delay, dc_delay.states(m) == ["CLOSING", "STOPPED", "OPENING", "OPEN"])
    dc_delay.wait(5000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_held_back_close_at_closed_leaves_the_stop_of_a_move_up_that_just_started(
    dc_delay: Door,
) -> None:
    """The door starts late. The delay ends in its first steps up, while it still reads CLOSED."""
    dc_delay.obstruction_sensor().durations(6, 6).calibrated(opened=40).closing_delay(1)
    m = dc_delay.mark()
    dc_delay.position(0.5).wait(2100).close().wait(800).steps(18, +1, 150)
    assert dc_delay.states(m) == ["OPENING"], dc_delay.trace(m)
    assert dc_delay.actions(m) == ["OPEN", "STOP"], dc_delay.trace(m)


def test_held_back_secplus1_move_down_is_dropped_while_the_door_closes(
    sp1_delay: Door,
) -> None:
    """Its STOP, timed from the end of the delay, would stop the door at the wrong place."""
    sp1_delay.opener("OPEN").durations(10, 10).closing_delay(8)
    m = sp1_delay.mark()
    sp1_delay.position(0.5).wait(1000).opener("CLOSING").wait(11000).opener("CLOSED")
    sp1_delay.wait(5000)
    assert sp1_delay.transmits(m) == [], sp1_delay.trace(m)


def test_held_back_secplus2_move_down_is_dropped_while_the_door_closes(
    sp2_delay: Door,
) -> None:
    sp2_delay.received("OPEN").durations(10, 10).closing_delay(8)
    m = sp2_delay.mark()
    sp2_delay.position(0.5).wait(1000).received("CLOSING").wait(11000)
    sp2_delay.received("CLOSED").wait(5000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_closing_delay_does_not_hold_back_open(dc_delay: Door) -> None:
    d = dc_delay.calibrated(at=0)
    d.closing_delay(5)
    d.open()
    assert d.actions() == ["OPEN"]


def test_unknown_timer_name_is_an_error(dc: Door) -> None:
    with pytest.raises(ValueError, match="encoder_stoped"):
        dc.timer_pending("encoder_stoped")


def test_a_door_restarted_after_a_stop_can_be_stopped_again(dc: Door) -> None:
    """A wall button restarts the door after ratgdo's STOP; a later Stop must still pulse."""
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().steps(20, -1, 300).stop().wait(3000)
    assert dc.actions(m) == ["STOP", "STOP"], dc.trace(m)


def test_ignored_close_does_not_fight_a_wall_button_open(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.close().wait(5000)
    assert dc.actions(m) == []
    dc.steps(6, +1, 300).wait(3000)
    assert dc.actions(m) == [], dc.trace(m)


def test_second_stop_is_not_sent_while_the_first_lands(dc: Door) -> None:
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().wait(1000).stop().wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.state == "STOPPED"


def test_close_while_opening_is_a_close_with_an_obstruction_sensor(dc: Door) -> None:
    dc.obstruction_sensor().calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(2000)
    assert dc.actions(m) == ["STOP", "CLOSE"], dc.trace(m)


def test_close_while_opening_leaves_a_spare_close_output_alone(dc: Door) -> None:
    """Without an obstruction sensor seen it is a TOGGLE, on the single button."""
    dc.discrete_pins(controls=False).calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(3000)
    assert [e.text for e in dc.pins(m)] == ["tx 1", "tx 0"] * 2, dc.trace(m)


def test_close_while_opening_uses_a_wired_close_output(dc: Door) -> None:
    """The Close output closes the door whatever it did last, so no TOGGLE is needed."""
    dc.discrete_pins().calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(3000)
    assert dc.actions(m) == ["STOP", "CLOSE"], dc.trace(m)
    levels = ["tx 1", "tx 0", "close 1", "tx 1", "close 0", "tx 0"]
    assert [e.text for e in dc.pins(m)] == levels, dc.trace(m)


def test_close_while_opening_survives_a_coasting_stop(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().steps(3, +1, 300).wait(4000)
    assert dc.actions(m) == ["STOP", "TOGGLE"], dc.trace(m)
    # No expiry or other warning: the close waits for the door to stop, however long it coasts
    assert not [e for e in dc.since(m, "log") if e.text.startswith("W ")], dc.trace(m)


def test_close_queued_while_opening_catches_a_wrong_way_start(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(2500)
    assert dc.actions(m) == ["STOP", "TOGGLE"], dc.trace(m)
    m2 = dc.mark()
    dc.steps(4, +1, 300)
    assert dc.logs("Wrong direction detected (wanted close, got opening)", m2), (
        dc.trace(m)
    )
    # The correction stops the door and sends the close again once it is at rest
    dc.wait(3000)
    assert dc.actions(m2) == ["STOP", "CLOSE"], dc.trace(m)


def test_position_timer_does_not_stop_a_queued_close(dc: Door) -> None:
    """A Close shortly before a position move's timer: the timer must not send a second STOP."""
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    dc.position(0.5)
    dc.steps(45, +1, 100)
    dc.close().wait(3000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)


def test_stop_cancels_the_close_queued_behind_a_stop(dc: Door) -> None:
    dc.calibrated(at=20)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().wait(500).stop().wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_stop_during_a_position_move_cancels_its_timer(dc: Door) -> None:
    dc.calibrated(at=0).durations(10, 10)
    m = dc.mark()
    # The Stop lands 1.4 s before the timer is due, and STOPPED only 2 s after the last step
    dc.position(0.5).steps(13, +1, 300).stop().wait(8000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)


def test_close_while_a_position_move_closes_goes_all_the_way(dc: Door) -> None:
    dc.calibrated(at=100).durations(10, 10)
    m = dc.mark()
    dc.position(0.5).steps(8, -1, 100)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.close()
    assert not dc.timer_pending("move_to_position"), dc.trace(m)
    dc.steps(92, -1, 100).wait(3000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_position_request_while_a_close_waits_replaces_it(dc: Door) -> None:
    dc.calibrated(at=20).durations(10, 10)
    dc.open().steps(6, +1, 300)
    m = dc.mark()
    dc.close().position(0.5).wait(3000)
    assert dc.actions(m) == ["STOP", "OPEN"], dc.trace(m)
    assert dc.logs("Moving to position 0.50", m), dc.trace(m)


def test_open_while_a_stop_lands_waits_for_the_door_to_stop(dc: Door) -> None:
    """The door is closing and a STOP is on its way: another pulse now could restart it."""
    dc.calibrated(at=80)
    dc.close().steps(6, -1, 300)
    m = dc.mark()
    dc.stop().wait(300).open()
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    dc.wait(3000)
    assert dc.actions(m) == ["STOP", "OPEN"], dc.trace(m)


def test_position_during_an_early_correction_waits_for_the_stop(dc: Door) -> None:
    """The state still reads STOPPED while the correction's STOP is on its way."""
    dc.calibrated(at=50).durations(10, 10)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(600)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.position(0.2)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc.trace(m)
    assert dc.logs("Moving to position 0.20", m), dc.trace(m)


def test_stop_during_an_early_correction_cancels_the_retry(dc: Door) -> None:
    """The state still reads STOPPED while the correction's STOP lands: a Stop replaces the retry."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(600)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.stop().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_stop_clears_the_intended_direction(dc: Door) -> None:
    """After a Stop, the wall button restarts the door the other way: no correction, no retry."""
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.stop().wait(300).steps(4, +1, 300).wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


def test_toggle_clears_the_intended_direction(dc: Door) -> None:
    """A Toggle while closing leaves the direction to the opener: reversing is not corrected."""
    dc.calibrated(at=50)
    dc.close().steps(4, -1, 300)
    m = dc.mark()
    dc.toggle().wait(300).steps(4, +1, 300).wait(3000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


def test_open_queued_behind_a_stop_that_starts_the_door_turns_it(dc: Door) -> None:
    """The opener ignores a position move, and the position timer's STOP pulse then starts the
    resting door. The Open queued behind it does not wait for the door to close.
    """
    dc.durations(10, 10).calibrated(at=50)
    dc.open().steps(20, +1, 150).wait(3000)  # a fast move: the watchdog learns its 2 s
    m = dc.mark()
    dc.position(0.8).wait(1100)
    dc.open().wait(300).steps(20, -1, 150).wait(4000)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP", "OPEN"], dc.trace(m)


def test_wrong_direction_is_retried_once(dc: Door) -> None:
    """The retry is the plain action with no intent: a second wrong-way start is left alone."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(4, +1, 300).wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc.trace(m)
    m2 = dc.mark()
    dc.steps(4, +1, 300).wait(3000)
    assert dc.actions(m2) == [], dc.trace(m)


def test_wrong_direction_caught_before_motion_is_reported_still_retries(
    dc: Door,
) -> None:
    """The door stops within half a second, so its state never left STOPPED."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc.trace(m)


def test_repeated_stop_does_not_hold_off_the_expiry(dc: Door) -> None:
    """The wall button restarts the door behind an unanswered STOP: pressing Stop every 3 s must
    not keep pushing the expiry back, so a later Stop goes out.
    """
    dc.calibrated(at=80)
    dc.close().steps(5, -1, 300)
    m = dc.mark()
    dc.stop()
    for _ in range(4):
        dc.steps(10, -1, 300).stop()
    assert dc.actions(m).count("STOP") >= 2, dc.trace(m)


def test_open_behind_an_ignored_position_stop_does_not_wait_forever(dc: Door) -> None:
    """The opener ignores a position move, so its timer's STOP lands on a door at rest: an Open
    queued behind that STOP must not wait for an encoder move that never comes.
    """
    dc.durations(10, 10).calibrated(at=50)
    m = dc.mark()
    dc.position(0.8).wait(3100)
    dc.open().wait(15000)
    m2 = dc.mark()
    dc.open().wait(100)
    assert dc.actions(m2) != [], dc.trace(m)


def test_slow_close_stopped_from_the_wall_then_open_is_not_corrected(dc: Door) -> None:
    """A slow door stopped by the wall button still holds the closing latch when Open is pressed:
    its first opening step is the right direction, not a wrong-way start.
    """
    dc.calibrated(at=80)
    dc.steps(8, -1, 2600).wait(3000)
    m = dc.mark()
    dc.open().wait(600).steps(4, +1, 2600)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


def test_close_after_a_stop_mid_open_sends_one_stop(dc: Door) -> None:
    """The door is still coasting from the Stop: a second STOP pulse would start it again."""
    dc.calibrated(at=0).steps(5, 1, 300).wait(300)
    m = dc.mark()
    dc.stop().wait(600).close().wait(25000)
    assert dc.actions(m) == ["STOP", "TOGGLE"], dc.trace(m)


def test_position_after_a_stop_sends_one_stop(dc: Door) -> None:
    """The door is still coasting from the Stop: the move waits for it, without a second STOP."""
    dc.durations(10, 10)
    dc.calibrated(at=0).steps(5, 1, 300).wait(300)
    m = dc.mark()
    dc.stop().wait(600).position(0.25).wait(25000)
    assert dc.actions(m) == ["STOP", "OPEN", "STOP"], dc.trace(m)


def test_toggle_during_an_early_correction_cancels_its_stop(dc: Door) -> None:
    """A Toggle in the 500 ms before the correction's STOP replaces it: no STOP pulse after."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(100)
    dc.toggle().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "TOGGLE"], dc.trace(m)


def test_stop_before_the_correction_stop_cancels_the_retry(dc: Door) -> None:
    """The door still reads at rest in the 500 ms before the correction's STOP: a Stop then
    replaces the retry, so the correction's STOP stops the door and no Close follows.
    """
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().steps(2, +1, 100).wait(100)
    dc.stop().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_lone_stop_on_a_slow_coast_does_not_warn(dc: Door) -> None:
    """Nothing waits behind a lone STOP, so its expiry drops nothing: no warning while the door
    coasts to a stop.
    """
    dc.calibrated(at=50).steps(4, +1, 1500)  # a slow door: the watchdog waits 3 s
    m = dc.mark()
    dc.stop().wait(2400).steps(1, +1).wait(8000)  # one more step as it coasts
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert not [e for e in dc.since(m, "log") if e.text.startswith("W ")], dc.trace(m)


def test_position_close_with_a_closing_delay_runs_its_full_time(dc_delay: Door) -> None:
    """The closing delay holds the pulse back: the position timer must run from the pulse.

    An 18 s door with a 5 s warning delay, asked for 50 %: 9 s of closing after the CLOSE.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.position(0.5).wait(5000)
    # the door closes after the delay (18 s for 100 steps): 50 steps to 50 %, then one as it stops
    dc_delay.steps(51, -1, 180).wait(3000)
    acts = dc_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "STOP"], dc_delay.trace(m)
    assert 8700 <= acts[1].t - acts[0].t <= 9300, dc_delay.trace(m)


def test_short_position_close_with_a_longer_closing_delay_stops_after_the_close(
    dc_delay: Door,
) -> None:
    """A move shorter than the delay must not send its STOP before the CLOSE, which would then
    run the door fully closed.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.position(0.9).wait(5000)
    dc_delay.steps(11, -1, 180).wait(3000)  # 10 steps to 90 %, then one as it stops
    acts = dc_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "STOP"], dc_delay.trace(m)
    assert 1500 <= acts[1].t - acts[0].t <= 2100, dc_delay.trace(m)


def test_secplus2_position_close_with_a_closing_delay_runs_its_full_time(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0 has a real STOP: with a 5 s warning delay, 50 % of an 18 s door is still
    9 s of closing after the CLOSE.
    """
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.position(0.5).wait(5000).received("CLOSING").wait(12000)
    acts = sp2_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "STOP"], sp2_delay.trace(m)
    assert 8700 <= acts[1].t - acts[0].t <= 9300, sp2_delay.trace(m)


def test_secplus2_short_position_close_with_a_longer_closing_delay_stops_after_the_close(
    sp2_delay: Door,
) -> None:
    """The STOP must not go out before the delayed CLOSE, or the door closes fully."""
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.position(0.9).wait(5000).received("CLOSING").wait(5000)
    acts = sp2_delay.since(m, "action")
    assert [e.text for e in acts] == ["CLOSE", "STOP"], sp2_delay.trace(m)
    assert 1500 <= acts[1].t - acts[0].t <= 2100, sp2_delay.trace(m)


def test_open_during_a_position_close_cancels_its_timer(dc: Door) -> None:
    """The Open replaces the move, and on a single-button opener it stops the door first: the move's
    timer must not send a STOP that restarts it.
    """
    dc.durations(10, 10).calibrated(at=100)
    m = dc.mark()
    # steps 1.5 s apart from 1 s to 8.5 s; the Open goes out at 8.5 s, before the move's timer
    # at 9 s and before the door's stop is seen
    dc.position(0.2).steps(6, -1, 1500)
    set_up(dc, dc.state == "CLOSING" and dc.timer_pending("move_to_position"))
    dc.open().wait(12000)  # the press stops the door: no more steps
    assert dc.actions(m) == ["CLOSE", "OPEN", "OPEN"], dc.trace(m)


def test_close_after_an_open_that_stopped_the_door_is_sent(dc: Door) -> None:
    """On a single-button opener the Open stops the closing door; a Close then must not be
    dropped as if the door were still closing.
    """
    dc.calibrated(at=100)
    m = dc.mark()
    dc.close().steps(4, -1, 300)
    dc.open().wait(500).close().wait(8000)  # the press stopped the door: no more steps
    assert dc.actions(m) == ["TOGGLE", "OPEN", "TOGGLE"], dc.trace(m)


def test_open_after_an_early_toggle_waits_for_the_door_to_stop(dc: Door) -> None:
    """The Toggle catches the door in its first steps, before it reads OPENING, and stops it:
    an Open right after must wait for the stop to be seen, not restart the door.
    """
    dc.calibrated(at=50).steps(2, +1, 300)  # started from the wall
    m = dc.mark()
    dc.toggle().wait(600).open().wait(8000)  # the press stopped it: no more steps
    acts = dc.since(m, "action")
    assert [e.text for e in acts] == ["TOGGLE", "OPEN"], dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[1].t >= stopped[0].t, dc.trace(m)


def test_position_move_stopped_early_from_the_wall_sends_no_stop(dc: Door) -> None:
    """The wall button stops the move in its first steps: once the door is seen at rest, the
    move's timer must not send a STOP that restarts it.
    """
    dc.durations(10, 10).calibrated(at=100)
    m = dc.mark()
    # stopped from the wall after two steps
    dc.position(0.2).steps(2, -1, 200).wait(12000)
    assert dc.actions(m) == ["CLOSE"], dc.trace(m)


def test_close_after_an_open_that_stopped_the_door_with_configured_pins_is_sent(
    dc: Door,
) -> None:
    """Every shipped config sets the discrete pins; without discrete_controls the Open is still a
    press of the single button, so the Close after it waits for the stop and goes out.
    """
    dc.discrete_pins(controls=False).calibrated(at=100)
    m = dc.mark()
    dc.close().steps(4, -1, 300)
    dc.open().wait(500).close().wait(8000)  # the press stopped the door: no more steps
    assert dc.actions(m) == ["TOGGLE", "OPEN", "TOGGLE"], dc.trace(m)


def test_open_ignored_at_open_while_the_door_starts_closing_leaves_stop_working(
    dc: Door,
) -> None:
    """The door starts closing from the wall and still reads OPEN: the Open sends no pulse, so
    nothing waits behind it, and a Stop once it reads CLOSING goes out.
    """
    dc.calibrated(at=100)
    m = dc.mark()
    dc.steps(2, -1, 200).open().steps(4, -1, 200)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.stop().wait(3000)  # long enough for a correction's STOP or retry
    assert dc.actions(m) == ["STOP"], dc.trace(m)
    assert not dc.logs("Wrong direction detected", m), dc.trace(m)


def test_wobble_at_closed_then_open_then_close_stops_the_door(dc: Door) -> None:
    """A one-step wobble at the closed end is not motion: the Open starts a resting door, and a
    Close once it reads OPENING stops it first.
    """
    dc.calibrated(at=0)
    m = dc.mark()
    dc.steps(1, +1).steps(1, -1, 100).wait(100).open().steps(6, +1, 200)
    assert dc.state == "OPENING", dc.trace(m)
    dc.close().wait(100)
    assert dc.actions(m)[:2] == ["OPEN", "STOP"], dc.trace(m)


def test_open_queued_behind_an_ignored_moves_stop_runs_at_rest(sp2: Door) -> None:
    """The opener ignores a position move, so its timer's STOP finds the door still STOPPED: a
    STOPPED report then is the rest the queued Open waits for, unchanged or not.
    """
    sp2.durations(10, 10).received("CLOSED").received("OPENING").wait(2000).received(
        "STOPPED"
    )
    m = sp2.mark()
    sp2.position(0.6).wait(
        4500
    )  # OPEN goes out, the door does not move; the timer sends STOP
    sp2.open().wait(200).received("STOPPED").wait(2500)
    assert sp2.actions(m) == ["OPEN", "STOP", "OPEN"], sp2.trace(m)


def test_open_that_stops_a_closing_door_is_not_corrected(dc: Door) -> None:
    """On a single-button opener the Open stops the closing door, which coasts one more step down:
    that step is not the door going the wrong way, so the Open runs again only once it is at rest.
    """
    dc.calibrated(at=100)
    m = dc.mark()
    dc.close().steps(4, -1, 300)
    dc.open().wait(200).steps(1, -1)  # one coasting step, then at rest
    set_up(dc, dc.actions(m) == ["TOGGLE", "OPEN"])
    dc.wait(8000)
    assert dc.actions(m) == ["TOGGLE", "OPEN", "OPEN"], dc.trace(m)
    assert dc.logs("Wrong direction", m) == [], dc.trace(m)


def test_position_in_a_wall_started_moves_first_steps_waits_for_the_stop(
    dc: Door,
) -> None:
    """A position request in a wall-started move's first steps, before the door reads moving,
    stops the door first and then moves to the target, rather than losing it to the press.
    """
    dc.durations(10, 10).calibrated(at=50).steps(2, +1, 300)  # started from the wall
    m = dc.mark()
    dc.position(0.2).wait(8000)  # the STOP pulse stopped it: no more steps
    acts = dc.since(m, "action")
    # STOP, then the move to 0.2 once the door is at rest, ended by its timer's STOP
    assert [e.text for e in acts] == ["STOP", "CLOSE", "STOP"], dc.trace(m)
    stopped = dc.logs("Encoder stopped", m)
    assert stopped, dc.trace(m)
    assert acts[1].t >= stopped[0].t, dc.trace(m)
    # the move's own timer ends it: 0.3 of a 10 s close
    assert acts[2].t - acts[1].t >= 3000, dc.trace(m)


def test_stop_during_the_closing_delay_cancels_the_close(dc_delay: Door) -> None:
    """The closing delay is a warning before the door moves: a Stop in it cancels the close."""
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.close().wait(2000).stop().wait(6000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_open_during_the_closing_delay_cancels_the_close(dc_delay: Door) -> None:
    """An Open in the closing delay cancels the close: the door stays open."""
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.close().wait(2000).open().wait(6000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_secplus2_stop_during_the_closing_delay_cancels_the_close(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a Stop in the closing delay cancels the close."""
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).stop().wait(6000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_open_during_the_closing_delay_cancels_the_close(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: an Open in the closing delay cancels the close, so nothing closes the door."""
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).open().wait(6000)
    acts = sp2_delay.actions(m)
    assert "TOGGLE" not in acts and "CLOSE" not in acts, sp2_delay.trace(m)


def test_toggle_during_the_closing_delay_cancels_the_close(dc_delay: Door) -> None:
    """A second press during the warning calls the close off, as a Stop does."""
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.close().wait(2000).toggle().wait(8000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)
    assert dc_delay.state == "OPEN", dc_delay.trace(m)


def test_secplus2_toggle_during_the_closing_delay_cancels_the_close(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a Toggle in the closing delay calls the close off."""
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).toggle().wait(8000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_stop_while_moving_during_a_held_back_toggle_sends_only_the_stop(
    dc_delay: Door,
) -> None:
    """A Toggle is held back by the closing delay whenever the door is not closed, also while it
    moves: a Stop then stops the door and calls the held-back Toggle off.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=50)
    dc_delay.open().steps(6, +1, 150)
    m = dc_delay.mark()
    dc_delay.toggle().wait(1000).stop().steps(1, +1, 150).wait(8000)
    assert dc_delay.actions(m) == ["STOP"], dc_delay.trace(m)


def test_secplus2_stop_while_moving_during_a_held_back_toggle_sends_only_the_stop(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a Stop while a Toggle is held back stops the door and calls the Toggle off."""
    sp2_delay.received("CLOSED").durations(18, 18).closing_delay(5)
    sp2_delay.open().received("OPENING")
    m = sp2_delay.mark()
    sp2_delay.toggle().wait(1000).stop().wait(500).received("STOPPED").wait(8000)
    assert sp2_delay.actions(m) == ["STOP"], sp2_delay.trace(m)


def test_position_open_during_the_closing_delay_cancels_the_close(
    dc_delay: Door,
) -> None:
    """A move up to a position replaces the close held back by the delay."""
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=50)
    m = dc_delay.mark()
    dc_delay.close().wait(2000).position(0.8).steps(30, +1, 180).wait(8000)
    # the move runs to 80 % and its timer stops it: nothing held back goes out into it
    assert dc_delay.actions(m) == ["OPEN", "STOP"], dc_delay.trace(m)


def test_secplus2_position_open_during_the_closing_delay_cancels_the_close(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a move up to a position replaces the close held back by the delay."""
    sp2_delay.received("STOPPED").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).position(0.8).received("OPENING").wait(8000)
    assert sp2_delay.actions(m) == ["OPEN", "STOP"], sp2_delay.trace(m)


def test_stop_during_the_closing_delay_of_a_position_close_cancels_it(
    dc_delay: Door,
) -> None:
    """A position close is held back by the delay like a Close: a Stop in it calls the move off,
    with no CLOSE and no STOP from the position timer.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    m = dc_delay.mark()
    dc_delay.position(0.5).wait(2000).stop().wait(20000)
    assert dc_delay.actions(m) == [], dc_delay.trace(m)


def test_secplus2_stop_during_the_closing_delay_of_a_position_close_cancels_it(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a Stop in the delay of a position close calls the move off."""
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.position(0.5).wait(2000).stop().wait(20000)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_secplus2_stop_during_the_closing_delay_sends_no_status_query(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: a Close queries the door's status once the move should be over; a close
    called off in its delay never moves the door, so no query follows.
    """
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).stop().wait(30000)
    assert not sp2_delay.since(m, "query_status"), sp2_delay.trace(m)
    assert sp2_delay.actions(m) == [], sp2_delay.trace(m)


def test_open_while_closing_during_a_held_back_toggle_is_sent_alone(
    dc_delay: Door,
) -> None:
    """The delay holds a Toggle back while the door closes: an Open then calls the Toggle off and
    still goes out, so nothing reverses the door after it.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=100)
    dc_delay.close().wait(5000).steps(8, -1, 150)
    m = dc_delay.mark()
    dc_delay.toggle().wait(1000).open().steps(8, +1, 150).wait(8000)
    assert dc_delay.actions(m) == ["OPEN"], dc_delay.trace(m)


def test_secplus2_open_while_closing_during_a_held_back_toggle_is_sent_alone(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0: an Open while a Toggle is held back during a close calls the Toggle off and
    still goes out.
    """
    sp2_delay.received("OPEN").durations(18, 18).closing_delay(5)
    sp2_delay.close().wait(5000).received("CLOSING")
    m = sp2_delay.mark()
    sp2_delay.toggle().wait(1000).open().wait(500).received("OPENING").wait(8000)
    assert sp2_delay.actions(m) == ["OPEN"], sp2_delay.trace(m)


def test_secplus2_open_during_the_delay_of_a_close_at_closed_opens(
    sp2_delay: Door,
) -> None:
    """With an obstruction sensor a Close at CLOSED is held back too: an Open in the delay calls it
    off and opens the door.
    """
    sp2_delay.obstruction_sensor().received("CLOSED").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).open().wait(500).received("OPENING").wait(8000)
    assert sp2_delay.actions(m) == ["OPEN"], sp2_delay.trace(m)


def test_secplus2_toggle_during_the_delay_of_a_close_at_closed_opens(
    sp2_delay: Door,
) -> None:
    """A Toggle at CLOSED opens the door: in the delay of a Close at CLOSED it calls the Close off
    and still goes out.
    """
    sp2_delay.obstruction_sensor().received("CLOSED").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.close().wait(2000).toggle().wait(500).received("OPENING").wait(8000)
    assert sp2_delay.actions(m) == ["TOGGLE"], sp2_delay.trace(m)


def test_secplus2_open_after_a_cancelled_position_close_reports_the_door_rising(
    sp2_delay: Door,
) -> None:
    """Security+ 2.0 estimates the position from the move: a position close called off in its delay
    never moved the door, so the Open after it reports the door rising.
    """
    sp2_delay.received("STOPPED").durations(18, 18).closing_delay(5)
    sp2_delay.position(0.2).wait(2000).stop().wait(1000)
    start = sp2_delay.door_position
    m = sp2_delay.mark()
    sp2_delay.open().received("OPENING").wait(3000)
    assert sp2_delay.door_position > start, sp2_delay.trace(m)


def test_stop_after_a_toggle_and_a_close_while_opening_sends_one_stop(
    dc_delay: Door,
) -> None:
    """The delay holds the Toggle back, the Close while opening sends a STOP: a Stop then drops
    what waits behind that STOP and the held-back Toggle, with no second pulse.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=50)
    dc_delay.open().steps(6, +1, 150)
    m = dc_delay.mark()
    dc_delay.toggle().wait(500).close().wait(300).stop().steps(1, +1, 150).wait(9000)
    assert dc_delay.actions(m) == ["STOP"], dc_delay.trace(m)


def test_position_while_opening_during_a_held_back_toggle_cancels_the_toggle(
    dc_delay: Door,
) -> None:
    """A position request while the door opens stops it first: the Toggle the delay holds back
    must not go out after that STOP and restart the door.
    """
    dc_delay.durations(18, 18).closing_delay(5).calibrated(at=20)
    dc_delay.open().steps(6, +1, 150)
    m = dc_delay.mark()
    dc_delay.toggle().steps(30, +1, 150).position(0.2).steps(3, +1, 150).wait(20000)
    # STOP, then the move down once at rest (held back by the delay), ended by its timer
    assert dc_delay.actions(m) == ["STOP", "CLOSE", "STOP"], dc_delay.trace(m)


def test_stop_calls_off_a_toggle_held_back_behind_an_unanswered_stop(
    dc_delay: Door,
) -> None:
    """The opener ignores a move and its STOP. The Toggle the closing delay holds back meanwhile
    must not start the door after the Stop."""
    dc_delay.durations(10, 10).closing_delay(5).calibrated(at=50)
    m = dc_delay.mark()
    dc_delay.position(0.7).wait(2500).toggle().wait(500).stop().wait(20000)
    assert dc_delay.actions(m) == ["OPEN", "STOP"], dc_delay.trace(m)


def test_secplus2_toggles_while_opening_keep_the_status_query(sp2_delay: Door) -> None:
    """Security+ 2.0: an Open queries the door's status once the move should be over. Toggles
    during the delay while the door opens do not stop that move, so the query still goes out.
    """
    sp2_delay.received("CLOSED").durations(18, 18).closing_delay(5)
    m = sp2_delay.mark()
    sp2_delay.open().wait(300).received("OPENING").wait(1000).toggle().wait(
        1000
    ).toggle().wait(25000)
    assert len(sp2_delay.since(m, "query_status")) == 1, sp2_delay.trace(m)


@pytest.mark.parametrize("board", ["dry", "sp2"])
def test_position_move_is_stopped_whatever_way_is_reported(
    board: str, request: pytest.FixtureRequest
) -> None:
    """A wrong CLOSING while the door opens: without its STOP the door would open fully."""
    door = request.getfixturevalue(board).durations(10, 10).received("CLOSED")
    m = door.mark()
    door.position(0.5).received("CLOSING").wait(8000)
    assert door.actions(m) == ["OPEN", "STOP"], door.trace(m)
