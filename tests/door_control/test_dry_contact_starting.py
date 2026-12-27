"""Dry contact with an encoder: door commands right after a press that starts the door, before the
encoder has shown it move."""

from __future__ import annotations

import pytest

from .door import SOFT_STOP_GAPS, Door, set_up

PRESSED_AGAIN = [
    pytest.param(0, "open", id="open_from_closed"),
    pytest.param(100, "close", id="close_from_open"),
    pytest.param(50, "open", id="open_from_partway"),
    pytest.param(50, "close", id="close_from_partway"),
]
STARTS = [
    *PRESSED_AGAIN,
    pytest.param(0, "toggle", id="toggle_from_closed"),
    pytest.param(100, "toggle", id="toggle_from_open"),
    pytest.param(50, "toggle", id="toggle_from_partway"),
]


@pytest.mark.parametrize("delay_ms", [20, 700, 1900])
@pytest.mark.parametrize(("at", "command"), STARTS)
def test_stop_right_after_a_press_goes_out(
    dc: Door, at: int, command: str, delay_ms: int
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(delay_ms).stop().wait(1000)
    assert dc.actions(m)[1:] == ["STOP"], dc.trace(m)


def test_stop_before_the_first_step_stops_the_door(dc: Door) -> None:
    """The door starts 500 ms after the press and coasts to rest after the Stop's."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(100).stop().wait(400).steps(4, +1, 120).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


@pytest.mark.parametrize(("at", "command"), PRESSED_AGAIN)
def test_same_command_again_does_not_stop_the_door(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(700)
    getattr(dc, command)()
    dc.wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)


@pytest.mark.parametrize(("at", "command"), PRESSED_AGAIN)
def test_same_command_goes_out_again_after_a_missed_press(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(2100)
    getattr(dc, command)()
    dc.wait(1000)
    assert len(dc.actions(m)) == 2, dc.trace(m)


@pytest.mark.parametrize(("at", "command"), STARTS)
def test_late_stop_after_a_missed_press_does_not_start_the_door(
    dc: Door, at: int, command: str
) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    getattr(dc, command)()
    dc.wait(2100).stop().wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)


@pytest.mark.parametrize("at", [0, 50])
def test_close_right_after_an_open_stops_the_door_first(dc: Door, at: int) -> None:
    dc.calibrated(at=at)
    m = dc.mark()
    dc.open().wait(700).close().wait(300).steps(5, +1, 120).wait(12000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)


def test_move_to_a_position_right_after_an_open_stops_the_door_first(dc: Door) -> None:
    """Not a second Open, which would stop the door with nothing to start it again."""
    dc.durations(10, 10).calibrated(at=20)
    m = dc.mark()
    dc.open().wait(700).position(0.6).wait(300).steps(5, +1, 120).wait(5000)
    assert dc.actions(m)[:3] == ["OPEN", "STOP", "OPEN"], dc.trace(m)


def test_toggle_right_after_a_close_stops_the_door_for_a_blocked_beam(dc: Door) -> None:
    """The door closes from OPEN onto whatever blocks the beam."""
    dc.obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).pin(True).wait(300).toggle().wait(1000)
    assert dc.actions(m) == ["CLOSE", "TOGGLE"], dc.trace(m)


@pytest.mark.parametrize("at", [0, 50])
def test_move_to_a_position_goes_out_for_a_door_stopped_before_its_first_step(
    dc: Door, at: int
) -> None:
    """The opener takes the Open and the Stop before the door moves, so the encoder shows no stop: the
    move goes out once the wait for one ends."""
    dc.durations(10, 10).calibrated(at=at)
    m = dc.mark()
    dc.open().wait(200).position(0.7).wait(13_000)
    assert dc.actions(m)[:3] == ["OPEN", "STOP", "OPEN"], dc.trace(m)


def test_close_after_an_open_goes_out_for_a_door_that_never_moved(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(200).close().wait(13_000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)


def test_open_right_after_a_close_opens_the_door_in_the_end(dc: Door) -> None:
    """The one button's press stops the closing door; the Open runs again once it is at rest."""
    dc.calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).open().wait(300).steps(4, -1, 120).wait(12_000)
    assert dc.actions(m) == ["TOGGLE", "OPEN", "OPEN"], dc.trace(m)


@pytest.mark.parametrize("steps_before", [0, 1])
def test_stop_goes_out_for_a_door_a_toggle_sent_down_onto_a_blocked_beam(
    dc: Door, steps_before: int
) -> None:
    """The door went up last, so the one button sends it down, before a second step shows that."""
    dc.obstruction_sensor().calibrated(at=20).steps(30, +1, 150).wait(20_000)
    m = dc.mark()
    dc.toggle().wait(600).steps(steps_before, -1).pin(True).wait(200).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_toggle_that_stops_a_starting_door_teaches_no_end(dc: Door) -> None:
    dc.load(0, 0, 0, False, False).wait(5000)
    m = dc.mark()
    dc.toggle().wait(700).toggle().wait(100).steps(6, +1, 150).wait(20_000)
    assert dc.state == "STOPPED", dc.trace(m)


@pytest.mark.parametrize("command", ["toggle", "stop"])
def test_stop_goes_out_for_a_door_that_the_press_after_a_missed_one_started(
    dc: Door, command: str
) -> None:
    """That press was meant to stop the door: the door runs, and the Stop is not taken for a repeat."""
    dc.calibrated(at=0).open().wait(1500)
    getattr(dc, command)()
    dc.wait(600).steps(25, +1, 150)
    m = dc.mark()
    dc.stop().wait(1000)
    assert dc.actions(m) == ["STOP"], dc.trace()


def test_wall_button_ends_the_wait_for_the_first_step(dc: Door) -> None:
    """It stopped the door before it moved: the next Open is no repeat."""
    dc.calibrated(at=0).wall_button(False).wait(60).wall_button(False)
    m = dc.mark()
    dc.open().wait(700).wall_button(False)  # ratgdo's own press is off the line
    dc.wall_button(True).wait(60).wall_button(True).wait(200)
    dc.wall_button(False).wait(60).wall_button(False).wait(200).open().wait(1000)
    assert dc.actions(m) == ["OPEN", "OPEN"], dc.trace(m)


def test_open_right_after_a_toggle_from_closed_does_not_stop_the_door(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.toggle().wait(700).open().wait(1000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def test_close_right_after_a_toggle_from_open_does_not_stop_the_door(dc: Door) -> None:
    dc.calibrated(at=100)
    m = dc.mark()
    dc.toggle().wait(700).close().wait(1000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def test_close_right_after_a_toggle_from_partway_stops_the_door_first(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.toggle().wait(700).close().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_close_once_a_toggled_door_reads_closing_sends_nothing(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.toggle().steps(6, -1, 200)
    assert dc.state == "CLOSING", dc.trace(m)
    dc.close().wait(200)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def test_stop_after_a_second_toggle_sends_nothing(dc: Door) -> None:
    """The second Toggle stopped the door: a Stop would start it again."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.toggle().wait(700).toggle().wait(700).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "TOGGLE"], dc.trace(m)


def test_a_stop_the_beam_calls_off_keeps_the_correction_of_the_open(dc: Door) -> None:
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    dc.open().wait(200).close().wait(100).pin(True).wait(400).steps(5, -1, 200)
    dc.wait(9000)
    assert dc.actions(m) == ["OPEN", "STOP", "OPEN"], dc.trace(m)


def test_open_after_a_toggle_from_partway_is_held_back_for_a_blocked_beam(
    dc: Door,
) -> None:
    """The door came down, so the Toggle opens it: an Open would stop it."""
    dc.obstruction_sensor().calibrated(at=60)
    dc.close().steps(10, -1, 200).stop().wait(12_000)
    m = dc.mark()
    dc.toggle().wait(700).pin(True).wait(300).open().wait(500)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


@pytest.mark.parametrize("blocked", [False, True])
def test_open_after_a_missed_close_does_not_wait_for_the_door_to_close(
    dc: Door, blocked: bool
) -> None:
    """The Open's press starts the door down. It is stopped and turned once its steps show that."""
    dc.obstruction_sensor().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).pin(blocked).wait(100).open().steps(20, -1, 150)
    assert dc.actions(m) == ["CLOSE", "OPEN", "STOP"], dc.trace(m)
    dc.wait(12_000)
    assert dc.actions(m) == ["CLOSE", "OPEN", "STOP", "OPEN"], dc.trace(m)


def test_close_after_a_missed_open_does_not_wait_for_the_door_to_open(dc: Door) -> None:
    dc.calibrated(at=0)
    m = dc.mark()
    dc.open().wait(800).close().steps(20, +1, 150)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP"], dc.trace(m)
    dc.wait(12_000)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP", "CLOSE"], dc.trace(m)


@pytest.mark.parametrize(
    ("command", "way", "end"),
    [("close", +1, "OPEN"), ("open", -1, "CLOSED")],
    ids=["close", "open"],
)
def test_a_remotes_move_after_a_missed_press_is_not_corrected(
    dc: Door, command: str, way: int, end: str
) -> None:
    """The door never moved after the press: what moves it later is not that press."""
    dc.calibrated(at=50)
    getattr(dc, command)().wait(2100)
    set_up(dc, len(dc.actions()) == 1 and dc.state == "STOPPED")
    m = dc.mark()
    dc.soft_stop_steps(50, way).wait(12_000)
    assert dc.actions(m) == [], dc.trace(m)
    assert dc.state == end, dc.trace(m)


@pytest.mark.parametrize(
    ("command", "way", "again"),
    [("close", -1, "CLOSE"), ("open", +1, "OPEN")],
    ids=["close", "open"],
)
def test_a_door_that_starts_late_and_then_turns_is_still_corrected(
    dc: Door, command: str, way: int, again: str
) -> None:
    """Its first step comes before the press counts as missed: the press was answered."""
    dc.calibrated(at=50)
    getattr(dc, command)().wait(1800)
    m = dc.mark()
    dc.steps(1, way, 300).steps(8, -way, 300).wait(12_000)
    assert dc.actions(m) == ["STOP", again], dc.trace(m)


def test_a_remotes_move_after_a_missed_correction_is_not_corrected(dc: Door) -> None:
    """The opener takes the correction's STOP and misses the press after it."""
    dc.calibrated(at=50)
    dc.close().wait(300).steps(8, +1, 150).wait(12_000)
    set_up(dc, dc.actions() == ["TOGGLE", "STOP", "CLOSE"])
    m = dc.mark()
    dc.soft_stop_steps(42, +1).wait(12_000)
    assert dc.actions(m) == [], dc.trace(m)


def test_a_close_held_back_since_the_wait_for_an_earlier_press_is_corrected(
    dc_delay: Door,
) -> None:
    """The wall button took over from the Open, whose 2 s end while the Close is held back."""
    dc_delay.calibrated(at=50).closing_delay(3)
    dc_delay.wall_button(False).wait(60).wall_button(False)
    dc_delay.open().wait(700).wall_button(False).wall_button(True).wait(60)
    dc_delay.wall_button(True).wait(200).wall_button(False).wait(60).wall_button(False)
    m = dc_delay.wait(100).mark()
    dc_delay.close().wait(3300).steps(8, +1, 300).wait(12_000)
    assert dc_delay.actions(m) == ["TOGGLE", "STOP", "CLOSE"], dc_delay.trace(m)


def test_a_door_that_coasts_after_the_open_stopped_it_gets_no_second_pulse(
    dc: Door,
) -> None:
    dc.calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).open().steps(12, -1, 150).wait(1000)
    assert dc.actions(m) == ["TOGGLE", "OPEN"], dc.trace(m)


def test_a_repeated_stop_does_not_restart_a_door_that_ran_to_its_end(dc: Door) -> None:
    """The opener missed the first Stop."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(20, +1, 150).stop().steps(30, +1, 150).wait(1500).stop().wait(1000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)


def test_a_repeated_stop_does_not_restart_a_door_that_coasted_slowly(dc: Door) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().steps(20, +1, 150).stop().wait(300).steps(1, +1).wait(900).steps(1, +1)
    dc.wait(1300).steps(1, +1).wait(600).stop().wait(1000)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)


def test_an_uncalibrated_open_counts_as_opening_before_its_first_step(dc: Door) -> None:
    """A Toggle would stop the opening door with the beam blocked."""
    dc.obstruction_sensor().load(0, 0, 0, False, False).wait(5000)
    m = dc.mark()
    dc.open().wait(700).pin(True).wait(300).toggle().wait(1000)
    assert dc.actions(m) == ["OPEN"], dc.trace(m)


def test_an_open_output_turns_a_door_that_has_not_left_the_end(dc: Door) -> None:
    """The Open counts as sent, so a Stop goes out and no correction closes the door again."""
    dc.discrete_pins().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(700).open().wait(700).stop().wait(1000)
    assert dc.actions(m) == ["CLOSE", "OPEN", "STOP"], dc.trace(m)


# A pulse that was to stop the door and did not, or was sent to one that never moved


def test_a_stop_of_a_door_that_never_moved_is_no_missed_stop_later(dc: Door) -> None:
    """The Close comes while the press that starts the next move is still held, so its STOP waits. The steps before
    that STOP are no sign of a missed one, which would press the button twice."""
    dc.discrete_pins().calibrated(at=50).open().wait(700).stop().wait(20_000)
    m = dc.mark()
    dc.open().wait(200).steps(1, +1, 100).close().steps(3, +1, 100).wait(1500)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)


def test_a_stop_goes_out_again_only_once_the_door_can_not_coast_any_more(
    dc: Door,
) -> None:
    dc.calibrated(at=20)
    m = dc.mark()
    dc.open().steps(20, +1, 150).stop().steps(13, +1, 150).stop().wait(10)
    assert dc.actions(m) == ["OPEN", "STOP"], dc.trace(m)
    dc.steps(4, +1, 150).stop().wait(10)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP"], dc.trace(m)


def test_a_stop_goes_out_though_a_move_to_a_position_waits_for_a_missed_one(
    dc: Door,
) -> None:
    dc.durations(20, 20).calibrated(at=20)
    m = dc.mark()
    dc.open().steps(20, +1, 150).position(0.3).steps(20, +1, 150).stop().wait(1000)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP"], dc.trace(m)


def test_a_stop_goes_out_on_an_uncalibrated_door_though_a_close_waits(dc: Door) -> None:
    dc.load(0, 0, 0, False, False).wait(5000)
    m = dc.mark()
    dc.open().steps(20, +1, 150).close().steps(20, +1, 150).stop().wait(1000)
    assert dc.actions(m) == ["OPEN", "STOP", "STOP"], dc.trace(m)


# A Toggle that starts the door a Stop has just stopped


@pytest.mark.parametrize("stop_after_ms", [600, 1500])
@pytest.mark.parametrize("toggle_after_ms", [700, 1500])
def test_stop_goes_out_after_a_toggle_started_the_stopped_door_again(
    dc: Door, toggle_after_ms: int, stop_after_ms: int
) -> None:
    """The first step comes later than the Stop, or the door reads STOPPED between the two presses."""
    dc.calibrated(at=50).open().steps(10, +1, 150).stop().wait(toggle_after_ms)
    m = dc.mark()
    dc.toggle().wait(stop_after_ms).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


@pytest.mark.parametrize(
    ("first", "way", "command"), [("close", -1, "open"), ("open", +1, "close")]
)
def test_stop_goes_out_after_a_toggle_replaced_what_waited_for_the_stop(
    dc: Door, first: str, way: int, command: str
) -> None:
    """The Close or the Open sent a STOP first, and the Toggle starts the door that one stopped."""
    getattr(dc.calibrated(at=50), first)()
    dc.steps(10, way, 150)
    getattr(dc, command)()
    dc.wait(700)
    m = dc.mark()
    dc.toggle().wait(600).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


@pytest.mark.parametrize("steps", [1, 2, 8])
def test_stop_after_a_toggle_whose_steps_have_come_leaves_the_door_partway(
    dc: Door, steps: int
) -> None:
    """The door turned, and coasts to rest after the last Stop: no end is learned there."""
    dc.calibrated(at=50).open().steps(10, +1, 150).stop().steps(2, +1, 200)
    dc.wait(500)
    before = dc.calibration
    m = dc.mark()
    dc.toggle().wait(400).steps(steps, -1, 150).stop().wait(150).steps(2, -1, 300)
    dc.wait(12_000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)
    assert dc.calibration[:2] == before[:2], dc.trace(m)


def test_stop_goes_out_after_a_toggle_that_followed_the_stop_of_a_starting_door(
    dc: Door,
) -> None:
    """The Stop ends the wait for the Open's first step, so the Toggle starts the door."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.open().wait(650).stop().wait(650).toggle().wait(650).stop().wait(1000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE", "STOP"], dc.trace(m)


def test_open_after_a_toggle_started_a_door_that_came_down_does_not_stop_it(
    dc: Door,
) -> None:
    """The Open and the Stop never moved the door, so its last move is still the one down: the Toggle
    opens it, and with the beam blocked an Open now would stop it on its way up."""
    dc.obstruction_sensor().calibrated(at=100).steps(50, -1, 150).wait(12_000)
    m = dc.mark()
    dc.open().wait(650).stop().wait(650).toggle().wait(650).pin(True).wait(650)
    dc.open().wait(3000)
    assert dc.actions(m) == ["OPEN", "STOP", "TOGGLE"], dc.trace(m)


def test_open_goes_out_for_a_blocked_beam_after_a_missed_toggle_during_the_coast(
    dc: Door,
) -> None:
    """The Toggle ends the move down that the Stop was stopping, and the opener misses it. The door is
    still known to have come down, so the Open can only open it."""
    dc.obstruction_sensor().calibrated(at=100).steps(50, -1, 150)
    dc.stop().steps(3, -1, 150).wait(300)
    m = dc.mark()
    dc.toggle().wait(2300).pin(True).wait(650).open().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "OPEN"], dc.trace(m)


def test_stop_goes_out_after_a_toggle_replaced_a_position_move_that_waited(
    dc: Door,
) -> None:
    dc.durations(15, 15).calibrated(at=50).open().steps(10, +1, 150).position(0.2)
    dc.wait(700)
    m = dc.mark()
    dc.toggle().wait(600).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_a_stop_does_not_open_a_door_that_just_closed_the_last_steps(dc: Door) -> None:
    """The move is too short to read CLOSING first."""
    dc.calibrated(at=3)
    m = dc.mark()
    dc.close().wait(300).steps(3, -1, 150).wait(750).stop().wait(1000)
    assert len(dc.actions(m)) == 1, dc.trace(m)
    assert dc.state == "CLOSED", dc.trace(m)


def test_stop_goes_out_after_a_toggle_once_the_door_reads_stopped(dc: Door) -> None:
    dc.calibrated(at=50).open().steps(10, +1, 150).stop().wait(2500)
    assert dc.state == "STOPPED", dc.trace()
    m = dc.mark()
    dc.toggle().wait(600).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_stop_goes_out_after_a_toggle_started_a_door_stopped_before_its_first_step(
    dc: Door,
) -> None:
    dc.calibrated(at=50).open().wait(700).stop().wait(2000)
    m = dc.mark()
    dc.toggle().wait(600).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)


def test_stop_after_a_toggle_stopped_a_door_that_missed_the_stop_sends_nothing(
    dc: Door,
) -> None:
    """The door steps for longer than it could coast, so the Toggle stopped it: a Stop would start it again."""
    dc.calibrated(at=20).open().steps(10, +1, 150).stop().steps(20, +1, 150)
    m = dc.mark()
    dc.toggle().wait(600).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


# An opener that reverses a closing door on the Stop's press


@pytest.mark.parametrize("wait_ms", [100, 1500])
def test_stop_after_a_toggle_stopped_a_reversed_door_sends_nothing(
    dc: Door, wait_ms: int
) -> None:
    """The Toggle stops the opening door: a Stop after it would start it again."""
    dc.calibrated(at=60).close().steps(10, -1, 150).stop().steps(5, +1, 150)
    assert dc.state == "OPENING", dc.trace()
    m = dc.mark()
    dc.toggle().wait(wait_ms).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE"], dc.trace(m)


def test_a_repeated_stop_stops_a_reversed_door(dc: Door) -> None:
    dc.calibrated(at=60).close().steps(10, -1, 150).stop().steps(5, +1, 150)
    m = dc.mark()
    dc.stop().wait(1000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)


# A Toggle around the wrong-direction correction, or called off


def test_stop_goes_out_after_a_toggle_that_followed_the_corrections_stop(
    dc: Door,
) -> None:
    """The door went up for a Close; the correction stopped it and the Toggle starts it again."""
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().wait(700).steps(6, +1, 150).wait(500)
    assert dc.actions(m) == ["TOGGLE", "STOP"], dc.trace(m)
    dc.toggle().wait(700).stop().wait(1000)
    assert dc.actions(m) == ["TOGGLE", "STOP", "TOGGLE", "STOP"], dc.trace(m)


def test_a_toggle_calls_off_the_corrections_stop_after_a_stop_replaced_its_retry(
    dc: Door,
) -> None:
    dc.calibrated(at=50)
    m = dc.mark()
    dc.close().wait(700).steps(3, +1, 100).stop().toggle().wait(3000)
    assert dc.actions(m) == ["TOGGLE", "TOGGLE"], dc.trace(m)


def test_a_toggle_that_replaced_a_waiting_close_and_is_called_off_leaves_one_stop(
    dc: Door,
) -> None:
    """The Close's STOP is still pressed: the Toggle waits for its release, and the Stop calls it off."""
    dc.calibrated(at=50).open().steps(10, +1, 150)
    m = dc.mark()
    dc.close().wait(100).toggle().wait(100).stop().wait(3000)
    assert dc.actions(m) == ["STOP"], dc.trace(m)


class OneButton:
    """A door on one button: each press stops it, or starts it the other way 400 ms later. 100 steps from
    end to end, slower into the ends, and it coasts for two steps after a press that stops it."""

    START_MS = 400
    STEP_MS = 150
    COAST_MS = (200, 300)

    def __init__(self, door: Door, position: int, last_direction: int) -> None:
        self.door = door
        self.position = position
        self.last_direction = last_direction
        self.direction = 0
        self.coast: list[int] = []  # the gaps before its last steps, once stopped
        self.ms = 0  # until the next step
        self.mark = door.mark()
        self.presses = 0

    def run(self, ms: int) -> OneButton:
        for _ in range(ms // 50):
            self.door.wait(50)
            presses = len(self.door.actions(self.mark))
            if presses > self.presses:
                self._pressed()
            self.presses = presses
            self._move(50)
        return self

    def run_to_press(self, number: int) -> None:
        for _ in range(400):
            if self.presses == number:
                return
            self.run(50)
        pytest.fail(f"no press {number}: {self.door.trace(self.mark)}")

    def _pressed(self) -> None:
        if self.direction:
            self.direction = 0
            self.coast = list(self.COAST_MS) if self.ms <= self._gap() else []
            self.ms = self.coast.pop(0) if self.coast else 0
        else:
            self.direction = self.last_direction = -self.last_direction
            self.coast = []
            self.ms = self.START_MS

    def _gap(self) -> int:
        """The gap before the next step."""
        left = 100 - self.position if self.last_direction > 0 else self.position
        slow = len(SOFT_STOP_GAPS)
        return SOFT_STOP_GAPS[slow - left] if 0 < left <= slow else self.STEP_MS

    def _move(self, ms: int) -> None:
        if self.ms <= 0:
            return
        self.ms -= ms
        if self.ms > 0:
            return
        self.position += self.last_direction
        self.door.steps(1, self.last_direction)
        if self.position in (0, 100):
            self.direction = 0
            self.coast = []
        elif self.direction:
            self.ms = self._gap()
        elif self.coast:
            self.ms = self.coast.pop(0)


@pytest.mark.parametrize(
    ("open_after_ms", "close_after_ms"),
    [(100, 800), (250, 400), (250, 800), (400, 250), (400, 400)],
)
@pytest.mark.parametrize("first", ["toggle", "close"])
def test_close_is_not_lost_after_an_open_that_waited_for_the_press_before_it(
    dc: Door, first: str, open_after_ms: int, close_after_ms: int
) -> None:
    """The first steps down come from the first press. They were taken for the Open going the wrong way."""
    dc.calibrated(at=100)
    opener = OneButton(dc, 100, last_direction=+1)
    getattr(dc, first)()
    opener.run(open_after_ms)
    dc.open()
    opener.run(close_after_ms)
    dc.close()
    opener.run(40000)
    assert opener.position == 0, dc.trace(opener.mark)
    assert dc.state == "CLOSED", dc.trace(opener.mark)


@pytest.mark.parametrize("again_after_ms", [300, 1000])
@pytest.mark.parametrize(
    ("command", "last_direction", "end"), [("open", +1, 100), ("close", -1, 0)]
)
def test_same_command_while_its_corrections_retry_starts_the_door_sends_nothing(
    dc: Door, command: str, last_direction: int, end: int, again_after_ms: int
) -> None:
    dc.calibrated(at=50)
    opener = OneButton(dc, 50, last_direction)
    getattr(dc, command)()
    opener.run_to_press(3)
    opener.run(again_after_ms)
    getattr(dc, command)()
    opener.run(30000)
    assert opener.presses == 3, dc.trace(opener.mark)
    assert opener.position == end, dc.trace(opener.mark)


@pytest.mark.parametrize("open_after_ms", [1500, 6000])
@pytest.mark.parametrize("first", ["toggle", "close"])
def test_open_stops_a_closing_door_and_then_opens_it(
    dc: Door, first: str, open_after_ms: int
) -> None:
    dc.calibrated(at=80)
    opener = OneButton(dc, 80, last_direction=+1)
    getattr(dc, first)()
    opener.run(open_after_ms)
    set_up(dc, dc.state == "CLOSING")
    dc.open()
    opener.run(40000)
    assert opener.position == 100, dc.trace(opener.mark)
    assert dc.actions(opener.mark)[1:] == ["OPEN", "OPEN"], dc.trace(opener.mark)
    assert dc.state == "OPEN", dc.trace(opener.mark)


@pytest.mark.parametrize(
    ("first", "way", "then", "presses"),
    [
        pytest.param("close", -1, "open", ["CLOSE", "OPEN"], id="open"),
        pytest.param("open", +1, "close", ["OPEN", "STOP"], id="close"),
    ],
)
def test_a_door_the_press_turned_is_not_started_again_once_a_remote_stops_it(
    dc: Door, first: str, way: int, then: str, presses: list[str]
) -> None:
    """Some openers turn a moving door on a press: it goes the way asked, and nothing waits any more."""
    dc.obstruction_sensor().calibrated(at=50)
    m = dc.mark()
    getattr(dc, first)().steps(8, way, 150)
    getattr(dc, then)().steps(1, way, 150).steps(12, -way, 150)
    dc.wait(12000)  # the remote stopped it
    assert dc.actions(m) == presses, dc.trace(m)
    assert dc.state == "STOPPED", dc.trace(m)


def test_stop_after_an_open_that_stopped_a_closing_door_calls_off_the_opening(
    dc: Door,
) -> None:
    dc.calibrated(at=80)
    opener = OneButton(dc, 80, last_direction=+1)
    dc.close()
    opener.run(3000)
    dc.open()
    opener.run(500)
    dc.stop()
    opener.run(20000)
    assert opener.presses == 2, dc.trace(opener.mark)
    assert dc.state == "STOPPED", dc.trace(opener.mark)


@pytest.mark.parametrize("start_ms", [70, 250, 400])
@pytest.mark.parametrize(
    ("at", "last_direction", "target"), [(47, +1, 80), (60, -1, 30)], ids=["up", "down"]
)
def test_a_move_whose_first_press_goes_the_wrong_way_ends_at_its_target(
    dc: Door, at: int, last_direction: int, target: int, start_ms: int
) -> None:
    dc.durations(15, 15).calibrated(at=at)
    opener = OneButton(dc, at, last_direction)
    opener.START_MS = start_ms
    dc.position(target / 100)
    opener.run(60000)
    assert abs(opener.position - target) <= 3, dc.trace(opener.mark)
    assert opener.presses == 4, dc.trace(opener.mark)  # the move, STOP, the move, STOP


def test_a_move_that_still_goes_the_wrong_way_is_corrected_once(dc: Door) -> None:
    """An encoder set up the wrong way round: no stopping and starting without end."""
    dc.durations(15, 15).calibrated(at=50)
    m = dc.mark()
    dc.position(0.8).wait(300).steps(4, -1, 150).wait(4000)
    assert dc.actions(m) == ["OPEN", "STOP", "OPEN"], dc.trace(m)
    dc.steps(8, -1, 150)
    assert dc.actions(m) == ["OPEN", "STOP", "OPEN"], dc.trace(m)


@pytest.mark.parametrize(("command", "end"), [("open", 100), ("close", 0)])
def test_a_command_during_the_correction_of_a_move_replaces_it(
    dc: Door, command: str, end: int
) -> None:
    dc.durations(15, 15).calibrated(at=47)
    opener = OneButton(dc, 47, last_direction=+1)
    dc.position(0.8)
    opener.run_to_press(2)
    getattr(dc, command)()
    opener.run(60000)
    assert opener.position == end, dc.trace(opener.mark)


def test_close_after_an_open_output_turned_a_starting_door_stops_it_first(
    dc: Door,
) -> None:
    """The door still reads OPEN, but the Open sends it up again: the Close is not taken for one it follows."""
    dc.discrete_pins().calibrated(at=100)
    m = dc.mark()
    dc.close().wait(650).open().wait(650).close().wait(13000)
    assert dc.actions(m) == ["CLOSE", "OPEN", "STOP", "CLOSE"], dc.trace(m)
