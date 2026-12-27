"""What DoorControl asks DoorEncoder, on boards with an encoder and without one."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes

import pytest

from .door import (
    ENC_SAVED_DIRECTION_KNOWN,
    END_STEPS,
    STOPPED_WAIT_MAX_MS,
    Door,
    EndStep,
    enum_name,
    pressed,
)

ANSWER_MS = 2000
# DoorPending
PENDING_NONE, PENDING_STOP, PENDING_OPEN = 0, 1, 2

WITHOUT = ("dry", "sp1", "sp2")
WITH = ("dc", "sp1_enc", "sp2_enc")
OPENER_REPORTS = ("sp1_enc", "sp2_enc")
STATES = ("OPEN", "CLOSED", "STOPPED", "OPENING", "CLOSING")
MOVING = ("OPENING", "CLOSING")


@pytest.fixture
def door(request: pytest.FixtureRequest) -> Door:
    """The board named by the test's parameter."""
    return request.getfixturevalue(request.param)


def boards(names: tuple[str, ...]) -> pytest.MarkDecorator:
    return pytest.mark.parametrize("door", names, indirect=True)


def dropped(d: Door, state: str) -> bool:
    """DoorControl takes in a door state: whether it is not to be shown."""
    return bool(d.lib.de_report_received(d.h, d.state_names.index(state)))


def press(d: Door, action: str) -> None:
    """A door command went out."""
    names = [enum_name(d.lib, "DoorAction", i) for i in range(5)]
    d.lib.de_press_sent(d.h, names.index(action))


def stop_wait(d: Door, pending: int) -> int:
    d.lib.de_set_pending(d.h, pending)
    return d.lib.de_stop_wait_ms(d.h, ANSWER_MS)


def by_hand(d: Door) -> Door:
    """A move the opener does not report, which latches the manual operation."""
    d.calibrated(at=0).received("CLOSED").steps(9, +1, 300)
    assert d.manually_operated
    return d


# A board without an encoder


@boards(WITHOUT)
@pytest.mark.parametrize("state", STATES)
def test_without_encoder_no_report_is_dropped(door: Door, state: str) -> None:
    assert not dropped(door, state)
    assert not dropped(door, state)  # nor a repeated one


@boards(WITHOUT)
def test_without_encoder_a_move_is_timed_from_its_reports(door: Door) -> None:
    assert door.lib.de_move_began(door.h, 5000) == 5000
    assert door.lib.de_move_arrived(door.h, 5000) == 5000


@boards(WITHOUT)
def test_without_encoder_the_position_is_estimated(door: Door) -> None:
    assert not door.lib.de_position_measured(door.h)


@boards(WITHOUT)
@pytest.mark.parametrize("pending", [PENDING_STOP, PENDING_OPEN])
def test_without_encoder_a_stop_waits_for_its_answer(door: Door, pending: int) -> None:
    assert stop_wait(door, pending) == ANSWER_MS


@boards(WITHOUT)
@pytest.mark.parametrize("state", STATES)
def test_without_encoder_no_move_starts_unseen(door: Door, state: str) -> None:
    door.received(state)
    assert not door.lib.de_move_starting(door.h)
    assert not door.lib.de_stop_missed(door.h)


@boards(WITHOUT)
def test_without_encoder_presses_and_stops_leave_no_trace(door: Door) -> None:
    m = door.mark()
    press(door, "STOP")
    door.lib.de_position_stop_sent(door.h)
    door.lib.de_stop_called_off(door.h)
    door.lib.de_show_arrived(door.h)
    door.wait(20000)
    assert not door.since(m), door.trace(m)


@boards(WITHOUT)
def test_without_encoder_the_hub_has_no_steps_to_take(door: Door) -> None:
    door.received("OPEN")
    m = door.mark()
    door.wait(100)
    door.lib.de_loop(door.h)
    assert not door.since(m), door.trace(m)


# With an encoder: the steps the hub takes from the pins


@pytest.fixture
def pins(door: Door) -> Iterator[ctypes.c_void_p]:
    """Pins wired to the door."""
    p = door.lib.ei_new()
    door.lib.de_wire(door.h, p)
    yield p
    door.lib.ei_free(p)


def cycle_up(d: Door, pins: ctypes.c_void_p) -> None:
    """One full cycle of the pins: a step up."""
    for a, b in ((1, 0), (1, 1), (0, 1), (0, 0)):
        d.lib.ei_pins(pins, a, b)


@boards(WITH)
def test_the_hub_takes_the_steps_from_the_pins(
    door: Door, pins: ctypes.c_void_p
) -> None:
    cycle_up(door, pins)
    cycle_up(door, pins)
    door.wait(100)
    door.lib.de_loop(door.h)
    assert door.lib.dc_enc_last(door.h) == 2
    door.wait(100)
    door.lib.de_loop(door.h)
    assert door.lib.dc_enc_last(door.h) == 2


# With an encoder: a report, and a door moved by hand


@boards(WITH)
@pytest.mark.parametrize("state", STATES)
def test_a_report_is_shown_while_no_one_moves_the_door(door: Door, state: str) -> None:
    assert not dropped(door, state)
    assert not dropped(door, state)


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_the_encoder_shows_the_door_until_the_opener_first_reports(
    door: Door, case: EndStep
) -> None:
    """After a restart Security+ loads the calibration but shows no state from it. With no report
    to compare it with, the move is not a manual one."""
    lower_end = 1 | ENC_SAVED_DIRECTION_KNOWN
    door.lib.dc_load_calibration(door.h, 0, 100, case.at, lower_end, 1)
    door.reverse(case.reverse)
    assert door.state == "UNKNOWN"
    door.soft_stop_steps(100, case.away).wait(STOPPED_WAIT_MAX_MS)
    assert door.states() == [case.leaving, case.other]
    assert not door.manually_operated


@boards(OPENER_REPORTS)
def test_the_old_state_repeated_is_dropped_while_moved_by_hand(door: Door) -> None:
    by_hand(door)
    assert dropped(door, "CLOSED")
    assert door.manually_operated


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("state", [*MOVING, "OPEN", "STOPPED"])
def test_a_new_report_ends_the_manual_operation(door: Door, state: str) -> None:
    by_hand(door)
    assert not dropped(door, state)
    assert not door.manually_operated


# A report of a move further into the end the door rests at (#680)

FURTHER = [
    pytest.param("CLOSED", "CLOSING", id="closed"),
    pytest.param("OPEN", "OPENING", id="open"),
]


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_only_a_move_past_the_end_the_door_rests_at_is_dropped(
    door: Door, case: EndStep
) -> None:
    door.calibrated(at=case.at).reverse(case.reverse).received(case.end)
    door.received(case.returning)
    assert door.state == case.end
    door.received(case.leaving)
    assert door.state == case.leaving


@boards(OPENER_REPORTS)
@pytest.mark.parametrize(("end", "further"), FURTHER)
def test_a_move_further_is_shown_when_the_count_is_not_at_that_end(
    door: Door, end: str, further: str
) -> None:
    """The opener said the door was at the end, but the encoder has it halfway."""
    door.calibrated(at=50).received(end)
    door.received(further)
    assert door.state == further


@boards(OPENER_REPORTS)
@pytest.mark.parametrize(("end", "further"), FURTHER)
def test_a_move_further_is_shown_before_the_ends_are_learned(
    door: Door, end: str, further: str
) -> None:
    door.received(end)
    door.received(further)
    assert door.state == further


@boards(OPENER_REPORTS)
def test_closing_repeated_after_a_close_leaves_the_door_closed(door: Door) -> None:
    """The reporter's close: the count stops at the end, then CLOSED once, then CLOSING on every poll."""
    door.calibrated(at=12, opened=12).received("OPEN").received("CLOSING")
    door.steps(12, -1, 800).wait(STOPPED_WAIT_MAX_MS)
    door.received("CLOSED")
    m = door.mark()
    for _ in range(10):
        door.received("CLOSING").wait(1300)
    assert door.state == "CLOSED", door.trace(m)


@pytest.mark.parametrize(
    ("at", "end", "further"), [(0, "CLOSED", "CLOSING"), (100, "OPEN", "OPENING")]
)
def test_a_move_further_in_security_1_polls_leaves_the_door_at_the_end(
    sp1_enc: Door, at: int, end: str, further: str
) -> None:
    """The same from the status bytes, which take two polls alike to count."""
    sp1_enc.calibrated(at=at).opener(end).wait(STOPPED_WAIT_MAX_MS)
    m = sp1_enc.mark()
    for _ in range(6):
        sp1_enc.opener(further).wait(1300)
    assert sp1_enc.state == end, sp1_enc.trace(m)


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_a_move_past_the_end_is_dropped_before_the_encoder_counts_as_stopped(
    door: Door, case: EndStep
) -> None:
    """After the slow last steps the encoder waits over 5 s for another one; the opener says the door
    is at the end, and then that it moves on, well before that."""
    door.calibrated(at=case.at + 10 * case.away).reverse(case.reverse)
    door.received(case.returning).soft_stop_steps(10, -case.away)
    door.wait(1200).received(case.end)
    m = door.mark()
    door.wait(1500).received(case.returning)
    assert door.state == case.end, door.trace(m)
    door.wait(STOPPED_WAIT_MAX_MS)
    assert door.state == case.end, door.trace(m)


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("gap", [150, 600])
@pytest.mark.parametrize("case", END_STEPS)
def test_a_dropped_report_repeated_as_the_door_leaves_stays_dropped(
    door: Door, case: EndStep, gap: int
) -> None:
    """The opener says it still moves into the end until the door is a few steps away from it. Taken
    in then, that would turn the encoder's direction around."""
    door.calibrated(at=case.at).reverse(case.reverse).received(case.end)
    door.wait(STOPPED_WAIT_MAX_MS).received(case.returning)
    m = door.mark()
    for _ in range(5):
        door.steps(1, case.away).wait(gap).received(case.returning)
    door.received(case.leaving)
    assert door.states(m) == [case.leaving], door.trace(m)
    assert door.reversed == case.reverse


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_the_end_reported_again_keeps_a_dropped_report_dropped(
    door: Door, case: EndStep
) -> None:
    """The opener still says the door is at the end, and then again that it moves into it, once the
    encoder shows it leaving."""
    door.calibrated(at=case.at).reverse(case.reverse).received(case.end)
    door.wait(STOPPED_WAIT_MAX_MS).received(case.returning)
    m = door.mark()
    for _ in range(9):
        door.steps(1, case.away).wait(300)
    door.received(case.end).received(case.returning)
    assert door.states(m) == [case.leaving], door.trace(m)
    assert door.reversed == case.reverse


def test_a_stopped_door_that_opens_keeps_a_dropped_closing_dropped(
    sp2_enc: Door,
) -> None:
    """A STOPPED shown as CLOSED is taken back once the encoder moves off the end: ratgdo works that
    out itself, the opener has said nothing new."""
    sp2_enc.calibrated(at=0).received("CLOSED").received("STOPPED")
    sp2_enc.wait(STOPPED_WAIT_MAX_MS).received("CLOSING")
    m = sp2_enc.mark()
    for _ in range(4):
        sp2_enc.steps(1, +1).wait(300).received("CLOSING")
    assert "CLOSING" not in sp2_enc.states(m), sp2_enc.trace(m)
    assert not sp2_enc.reversed


@boards(OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_the_encoder_shows_a_move_the_opener_hides_behind_a_dropped_report(
    door: Door, case: EndStep
) -> None:
    door.calibrated(at=case.at).reverse(case.reverse).received(case.end)
    door.wait(STOPPED_WAIT_MAX_MS).received(case.returning)
    for _ in range(9):
        door.steps(1, case.away).wait(300).received(case.returning)
    assert door.state == case.leaving
    for _ in range(9):
        door.steps(1, -case.away).wait(300).received(case.returning)
    assert door.state == case.returning
    door.received(case.end).wait(STOPPED_WAIT_MAX_MS)
    assert door.state == case.end


def _ends_two_steps_after_the_report(door: Door, case: EndStep) -> int:
    """The mark from just after the report of the end."""
    door.calibrated(at=case.at + 10 * case.away).reverse(case.reverse)
    door.received(case.returning).steps(8, -case.away, 600).wait(600)
    door.received(case.end)
    m = door.mark()
    for _ in range(2):
        door.steps(1, -case.away).wait(700).received(case.returning)
    door.wait(STOPPED_WAIT_MAX_MS).received(case.returning)
    return m


@boards(("sp2_enc",))
@pytest.mark.parametrize("case", END_STEPS)
def test_an_end_reported_two_steps_early_is_shown_once_the_encoder_stops(
    door: Door, case: EndStep
) -> None:
    """The last steps show the move again; the false reports among them do not hold it there."""
    m = _ends_two_steps_after_the_report(door, case)
    assert door.states(m) == [case.returning, case.end], door.trace(m)


@boards(("sp1_enc",))
@pytest.mark.parametrize("case", END_STEPS)
def test_an_end_reported_two_steps_early_stays_shown_with_slow_polls(
    door: Door, case: EndStep
) -> None:
    """The steps are over before they count as a move the opener does not know of."""
    m = _ends_two_steps_after_the_report(door, case)
    assert door.states(m) == [], door.trace(m)
    assert door.state == case.end


@boards(OPENER_REPORTS)
def test_a_dropped_report_keeps_the_manual_operation(door: Door) -> None:
    """The door closed by hand rests at the end: a false CLOSING does not end the mark."""
    by_hand(door).steps(9, -1, 300).wait(STOPPED_WAIT_MAX_MS)
    assert door.state == "CLOSED"
    door.received("CLOSING")
    assert door.state == "CLOSED"
    assert door.manually_operated


def test_a_dropped_closing_keeps_a_stopped_shown_closed(sp2_enc: Door) -> None:
    """The opener would open the door on a Close after its STOPPED at the bottom, so none goes out."""
    sp2_enc.calibrated(at=0).obstruction_sensor()
    sp2_enc.received("CLOSED").received("STOPPED").received("CLOSING")
    assert sp2_enc.state == "CLOSED"
    m = sp2_enc.mark()
    sp2_enc.close().wait(5000)
    assert pressed(sp2_enc, m) == [], sp2_enc.trace(m)


@boards(WITHOUT)
@pytest.mark.parametrize(("end", "further"), FURTHER)
def test_without_encoder_a_move_further_is_shown(
    door: Door, end: str, further: str
) -> None:
    door.received(end)
    door.received(further)
    assert door.state == further


@boards(OPENER_REPORTS)
def test_a_turn_back_right_after_leaving_the_end_is_shown(door: Door) -> None:
    """The count is still within a step of the closed end when the door reverses."""
    door.calibrated(at=0).received("CLOSED").received("OPENING").steps(1, +1, 300)
    door.received("CLOSING")
    assert door.state == "CLOSING"


# When a move began and arrived


def test_a_move_is_timed_from_its_first_step_to_its_last(dc: Door) -> None:
    dc.calibrated(at=0)
    first = dc.now
    dc.steps(3, +1, 200)
    last = dc.now
    dc.wait(400)
    assert dc.lib.de_move_began(dc.h, dc.now) == first
    assert dc.lib.de_move_arrived(dc.h, dc.now) == last


@boards(OPENER_REPORTS)
def test_an_opener_that_reports_times_the_move(door: Door) -> None:
    door.calibrated(at=0).received("CLOSED").steps(3, +1, 200).wait(400)
    assert door.lib.de_move_began(door.h, 5000) == 5000
    assert door.lib.de_move_arrived(door.h, 5000) == 5000


# A door at its end, before its stopped wait has run out


def test_a_door_still_at_its_end_is_shown_there(dc: Door) -> None:
    dc.calibrated(at=0).soft_stop_steps(100, +1).wait(499)
    dc.lib.de_show_arrived(dc.h)
    assert dc.state == "OPENING", dc.trace()
    dc.wait(1)
    dc.lib.de_show_arrived(dc.h)
    assert dc.state == "OPEN", dc.trace()


@boards(OPENER_REPORTS)
def test_an_opener_that_reports_shows_the_end_itself(door: Door) -> None:
    door.calibrated(at=0).received("OPENING").soft_stop_steps(100, +1).wait(1000)
    m = door.mark()
    door.lib.de_show_arrived(door.h)
    assert not door.since(m), door.trace(m)


# Whether the count gives the position


@boards(WITH)
def test_the_sensor_measures_the_position(door: Door) -> None:
    assert door.lib.de_position_measured(door.h)


# How long what waits behind a STOP waits


@pytest.mark.parametrize("pending", [PENDING_STOP, PENDING_OPEN])
def test_at_rest_a_stop_waits_for_its_answer_and_the_stop(
    dc: Door, pending: int
) -> None:
    dc.calibrated(at=0)
    assert stop_wait(dc, pending) == ANSWER_MS + STOPPED_WAIT_MAX_MS


def test_the_stopped_watchdog_ends_the_wait_of_a_moving_door(dc: Door) -> None:
    dc.calibrated(at=0).steps(3, +1, 200)
    assert stop_wait(dc, PENDING_OPEN) == 0


def test_a_lone_stop_keeps_its_wait_while_the_door_moves(dc: Door) -> None:
    """Nothing waits behind it, and a door restarted from the wall can be stopped again."""
    dc.calibrated(at=0).steps(3, +1, 200)
    assert stop_wait(dc, PENDING_STOP) == ANSWER_MS + 2000


@boards(OPENER_REPORTS)
def test_an_opener_that_reports_ends_the_wait_itself(door: Door) -> None:
    door.calibrated(at=0).received("CLOSED").steps(3, +1, 200)
    assert stop_wait(door, PENDING_OPEN) == ANSWER_MS


# The presses and the STOP of a move to a position


@boards(WITH)
def test_a_stop_marks_the_next_stop(door: Door) -> None:
    door.calibrated(at=50)
    press(door, "STOP")
    assert door.lib.de_take_stop_sent(door.h)


@boards(WITH)
@pytest.mark.parametrize("action", ["OPEN", "CLOSE", "TOGGLE"])
def test_a_press_at_rest_marks_no_stop(door: Door, action: str) -> None:
    door.calibrated(at=50)
    press(door, action)
    assert not door.lib.de_take_stop_sent(door.h)


@boards(WITH)
@pytest.mark.parametrize("action", ["OPEN", "CLOSE", "TOGGLE"])
def test_a_press_while_the_count_moves_marks_a_stop(door: Door, action: str) -> None:
    door.calibrated(at=50).steps(1, +1)
    press(door, action)
    assert door.lib.de_take_stop_sent(door.h)


@boards(WITH)
def test_the_stop_of_a_position_move_is_no_end(door: Door) -> None:
    door.lib.de_position_stop_sent(door.h)
    assert door.lib.de_take_position_stop(door.h)


@boards(WITH)
def test_that_stop_called_off_leaves_a_real_end(door: Door) -> None:
    door.lib.de_position_stop_sent(door.h)
    door.lib.de_stop_called_off(door.h)
    assert not door.lib.de_take_position_stop(door.h)


# A move's first steps


def test_two_steps_the_same_way_start_a_move(dc: Door) -> None:
    dc.calibrated(at=50).steps(2, +1, 200)
    assert dc.lib.de_move_starting(dc.h)


def test_one_step_is_a_wobble(dc: Door) -> None:
    dc.calibrated(at=50).steps(1, +1)
    assert not dc.lib.de_move_starting(dc.h)


def test_a_step_and_one_back_is_a_wobble(dc: Door) -> None:
    dc.calibrated(at=50).steps(1, +1).wait(200).steps(1, -1)
    assert not dc.lib.de_move_starting(dc.h)


@boards(OPENER_REPORTS)
def test_the_encoder_does_not_say_a_move_starts_where_the_opener_reports_it(
    door: Door,
) -> None:
    door.calibrated(at=50).received("STOPPED").steps(2, +1, 200)
    assert not door.lib.de_move_starting(door.h)


# A pulse meant to stop the door that did not


def test_steps_long_after_a_stop_show_it_was_missed(dc: Door) -> None:
    press(dc.calibrated(at=50).steps(5, +1, 150), "STOP")
    dc.steps(15, +1, 150)
    assert dc.lib.de_stop_missed(dc.h)


def test_a_coast_after_a_stop_is_no_missed_one(dc: Door) -> None:
    press(dc.calibrated(at=50).steps(5, +1, 150), "STOP")
    dc.steps(13, +1, 150)
    assert not dc.lib.de_stop_missed(dc.h)


def test_a_move_without_a_stop_missed_none(dc: Door) -> None:
    dc.calibrated(at=50).steps(30, +1, 150)
    assert not dc.lib.de_stop_missed(dc.h)


@pytest.mark.parametrize(
    ("command", "way"), [("open", +1), ("close", -1), ("toggle", +1)]
)
def test_a_new_move_forgets_a_stop_the_door_never_moved_after(
    dc: Door, command: str, way: int
) -> None:
    press(dc.calibrated(at=50), "STOP")
    getattr(dc.wait(20_000), command)()
    dc.steps(3, way, 100)
    assert not dc.lib.de_stop_missed(dc.h), dc.trace()


@boards(OPENER_REPORTS)
def test_a_missed_stop_is_the_openers_to_report(door: Door) -> None:
    press(door.calibrated(at=50).received("OPENING").steps(5, +1, 150), "STOP")
    door.steps(15, +1, 150)
    assert not door.lib.de_stop_missed(door.h)


# What Security+ 2.0 makes of an opener that answers STOPPED at the closed end after a restart


@pytest.mark.parametrize(("position", "shown"), [(0.0, "CLOSED"), (0.5, "STOPPED")])
def test_without_encoder_the_saved_position_says_where_the_door_was(
    sp2: Door, position: float, shown: str
) -> None:
    assert sp2.restored_position(position).received("STOPPED").state == shown


@pytest.mark.parametrize("position", [0.0, 0.5])
def test_with_encoder_the_calibration_says_so_and_not_the_saved_position(
    sp2_enc: Door, position: float
) -> None:
    sp2_enc.calibrated(at=0).restored_position(position)
    assert sp2_enc.received("STOPPED").state == "CLOSED"


@pytest.mark.parametrize("position", [0.0, 0.5])
@pytest.mark.parametrize(
    "load",
    [(0, 0, 0, False, False), (0, 100, 0, True, True)],
    ids=["uncalibrated", "direction_unknown"],
)
def test_with_encoder_and_no_known_closed_end_a_stop_is_shown(
    sp2_enc: Door, position: float, load: tuple[int, int, int, bool, bool]
) -> None:
    sp2_enc.load(*load).restored_position(position)
    assert sp2_enc.received("STOPPED").state == "STOPPED"


# After boot, where the encoder is the only source of the door's state (DryContact::sync())


def sync(d: Door) -> None:
    d.lib.de_sync(d.h)
    d.wait(0)  # collects what it did


@pytest.mark.parametrize(
    ("count", "state", "position"),
    [(0, "CLOSED", 0.0), (42, "STOPPED", 0.42), (100, "OPEN", 1.0)],
)
def test_a_sync_shows_the_saved_count(
    dc: Door, count: int, state: str, position: float
) -> None:
    dc.lib.dc_load_calibration(dc.h, 0, 100, count, 1, 1)
    sync(dc)
    assert (dc.state, dc.door_position) == (state, pytest.approx(position))
    assert dc.lib.de_sensor_shown(dc.h) == count


def test_a_sync_with_no_ends_learned_shows_no_state(dc: Door) -> None:
    dc.lib.dc_load_calibration(dc.h, 0, 0, 7, 0, 0)
    sync(dc)
    assert dc.state == "UNKNOWN"
    assert dc.logs("Encoder not yet calibrated; door state unknown")
    assert dc.lib.de_sensor_shown(dc.h) == 7


@pytest.mark.parametrize("count", [-5, 105])
def test_a_count_outside_the_ends_at_boot_clears_them(dc: Door, count: int) -> None:
    """The door was moved while the power was off."""
    dc.lib.dc_load_calibration(dc.h, 0, 100, count, 1, 1)
    sync(dc)
    assert dc.logs("Encoder moved while powered off; clearing calibration")
    assert dc.state == "UNKNOWN"
    assert dc.lib.de_sensor_shown(dc.h) == 0


def test_only_the_first_sync_looks_for_a_move_with_the_power_off(dc: Door) -> None:
    dc.lib.dc_load_calibration(dc.h, 0, 100, 0, 1, 1)
    sync(dc)
    dc.lib.dc_load_calibration(dc.h, 0, 100, 105, 1, 1)
    m = dc.mark()
    sync(dc)
    assert not dc.logs("Encoder moved while powered off", m)


@pytest.mark.parametrize("build", OPENER_REPORTS)
@pytest.mark.parametrize("case", END_STEPS)
def test_a_short_push_by_hand_is_shown_once_the_door_stops(
    request: pytest.FixtureRequest, build: str, case: EndStep
) -> None:
    """The door left its end for less time than the opener has to report it."""
    door = request.getfixturevalue(build).calibrated(at=case.at).reverse(case.reverse)
    door.received(case.end)
    m = door.mark()
    door.steps(4, case.away, 150).wait(12_000)
    assert door.states(m) == ["STOPPED"], door.trace(m)
    assert door.manually_operated, door.trace(m)


@boards(OPENER_REPORTS)
def test_a_wobble_at_rest_is_no_push_by_hand(door: Door) -> None:
    """The opener has the door at an end that the count has a few steps away."""
    door.calibrated(at=5).received("CLOSED")
    m = door.mark()
    door.steps(1, +1).wait(12_000)
    assert not door.manually_operated, door.trace(m)
