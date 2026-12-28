"""Security+ 1.0, where the door has one toggle button: Secplus1Door turns open, close and stop into
toggle sequences and follows the door status the opener reports when polled. The opener here
reports each state twice in a row, which is how a status is confirmed without a 0x37 wall panel.
Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

from itertools import pairwise
from typing import TYPE_CHECKING

import pytest

from .door import (
    DOOR_PRESS,
    DOOR_RELEASE,
    EMULATION_BURST,
    EMULATION_POLLS,
    LIGHT_ON,
    LIGHT_PRESS,
    QUERY_OTHER_STATUS,
    SECPLUS1_STATUS,
    SOFT_STOP_GAPS,
    Door,
    set_up,
)

if TYPE_CHECKING:
    from collections.abc import Callable

# Answers of openers whose door is at rest at CLOSED
CLOSED_AS_001 = pytest.mark.parametrize("resp", [0x51, 0xB1])


def test_status_is_published_once_confirmed(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.status(0x01)
    assert sp1.states(m) == []
    assert sp1.state == "CLOSED"
    sp1.status(0x01)
    assert sp1.states(m) == ["OPENING"]


def test_0x37_panel_status_needs_no_confirmation(sp1: Door) -> None:
    sp1.panel_0x37().status(0x05)
    assert sp1.state == "CLOSED"
    m = sp1.mark()
    sp1.open().run(1000)
    # A 0x37 panel polls the opener itself, so no status query follows the toggle
    assert sp1.sent(m) == ["30", "31"]
    sp1.status(0x01)
    assert sp1.states(m) == ["OPENING"]


@CLOSED_AS_001
def test_closed_at_rest_as_001_after_boot(sp1: Door, resp: int) -> None:
    """Some openers report closed at rest with low bits 001, also as the first answer (#582)."""
    sp1.status(resp).status(resp)
    assert sp1.state == "CLOSED"


@CLOSED_AS_001
def test_closed_at_rest_as_001_or_101(sp1: Door, resp: int) -> None:
    """The same opener sometimes answers with low bits 101 instead: the door stays CLOSED (#582)."""
    as_101 = resp | 0x04
    sp1.status(as_101).status(as_101)
    set_up(sp1, sp1.state == "CLOSED")
    m = sp1.mark()
    sp1.status(resp).status(resp).status(as_101).status(as_101).status(resp).status(
        resp
    )
    assert sp1.states(m) == []


def test_0x11_is_opening_not_closed(sp1: Door) -> None:
    """Bit 4 alone does not mean closed at rest: an open the opener reports as 0x11 for the whole
    travel shows OPENING, not CLOSED then OPEN (#730). Only 0x51 and 0xB1 are closed at rest (#582).
    """
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.status(0x11).status(0x11).wait(10000).opener("OPEN")
    assert sp1.states(m) == ["OPENING", "OPEN"]


def test_open_from_closed_is_one_toggle(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.open()
    assert sp1.transmits(m) == ["TOGGLE_DOOR_PRESS"]
    sp1.wait(600).opener("OPENING").wait(10000).opener("OPEN")
    assert sp1.toggles(m) == 1
    assert sp1.states(m) == ["OPENING", "OPEN"]


def test_close_from_open_is_one_toggle(sp1: Door) -> None:
    sp1.opener("OPEN")
    m = sp1.mark()
    sp1.close().wait(600).opener("CLOSING")
    assert sp1.toggles(m) == 1
    assert sp1.state == "CLOSING"


def test_stop_while_opening_is_one_toggle(sp1: Door) -> None:
    sp1.opener("CLOSED").open().run(600).opener("OPENING")
    m = sp1.mark()
    sp1.stop().run(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 1
    assert sp1.state == "STOPPED"


def test_close_right_after_a_stop_while_closing_keeps_the_stop_sequence(
    sp1: Door,
) -> None:
    """A Close pressed once the Stop's toggle is out, and before its reversal is reported, waits behind
    the STOP: the Stop's second toggle still goes out at OPENING, and the Close goes out once the door
    is at rest."""
    sp1.opener("OPEN").close().run(600).opener("CLOSING")
    m = sp1.mark()
    sp1.stop().run(700).close().run(300).opener("OPENING")
    assert sp1.toggles(m) == 2, sp1.trace(m)
    sp1.run(600).opener("STOPPED").run(3000)
    assert sp1.toggles(m) == 3, sp1.trace(m)


def test_next_step_held_by_the_bus_keeps_the_sequence(sp1: Door) -> None:
    """Each step waits for its own press's answer: the first press's wait ends while a busy bus holds
    the second, and must not end the sequence."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(1900).status(0x04)
    sp1.run(400, busy=True).run(300).opener("STOPPED").run(1000)
    assert sp1.toggles(m) == 3, sp1.trace(m)


def test_open_called_off_by_a_held_back_close_leaves_no_step_behind(
    sp1_delay: Door,
) -> None:
    """The closing delay holds the Close, and the Open's press never goes out: a door closed from the
    wall during the delay is left alone."""
    sp1_delay.closing_delay(10).opener("STOPPED")
    m = sp1_delay.mark()
    sp1_delay.open().run(100, busy=True).close().run(3000)
    sp1_delay.opener("CLOSING").run(2000)
    assert sp1_delay.presses(m) == 0, sp1_delay.trace(m)


def test_close_after_a_sync_during_a_move_does_not_wait_for_the_end(sp1: Door) -> None:
    """A Sync forgets the opener's state, so the Close's STOP takes no press. What waits behind it is
    dropped after a while, not run when the door gets to OPEN."""
    sp1.opener("OPENING").start_wall_panel_search()
    m = sp1.mark()
    sp1.close().run(4000).opener("OPEN").run(3000)
    assert sp1.presses(m) == 0, sp1.trace(m)


def _predicted_wrong(sp1: Door) -> int:
    """An Open's press is out for a door ratgdo saw stop on its way down, so it should open."""
    sp1.opener("CLOSING").opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(100)
    assert sp1.presses(m) == 1, sp1.trace(m)
    return m


def test_repeated_open_turns_a_door_that_closes_after_all(sp1: Door) -> None:
    """Someone moved the door up in between, unseen."""
    m = _predicted_wrong(sp1)
    sp1.open().run(300).opener("CLOSING").run(1000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_repeated_open_opens_a_door_that_closed_after_all(sp1: Door) -> None:
    """The door stood just above the floor: it is CLOSED before its first report."""
    m = _predicted_wrong(sp1)
    sp1.open().run(300).opener("CLOSED").run(1000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_open_just_above_the_floor_opens_a_door_that_closed_first(sp1: Door) -> None:
    """The first press closes the door, which reaches CLOSED before its first report."""
    sp1.opener("OPENING").opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(600).opener("CLOSED").run(1000).opener("OPENING").run(3000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_close_after_an_ignored_one_still_closes_the_door(sp1: Door) -> None:
    """The door stopped on its way down and did not move since, so the second Close's press opens it:
    it is stopped and closed."""
    sp1.opener("CLOSING").opener("STOPPED")
    sp1.close().run(3000)
    m = sp1.mark()
    sp1.close().run(300).opener("OPENING").run(600).opener("STOPPED").run(1000)
    assert sp1.presses(m) == 3, sp1.trace(m)


def test_a_toggle_that_stopped_an_unreported_close_keeps_the_way_down(
    sp1: Door,
) -> None:
    """The Close started the door down and the Toggle stopped it, but no report showed either. The
    last move was down, so the next Close opens the door: it is then stopped and closed."""
    sp1.opener("OPENING").opener("STOPPED")
    sp1.close().run(100).toggle().run(3000)
    m = sp1.mark()
    sp1.close().run(300).opener("OPENING").run(600).opener("STOPPED").run(1000)
    assert sp1.presses(m) == 3, sp1.trace(m)


def test_a_move_the_opener_answers_late_is_still_stopped(sp1: Door) -> None:
    """It reports CLOSED once more past the press's answer window, then starts to open."""
    sp1.durations(12, 12).opener("CLOSED")
    m = sp1.mark()
    sp1.position(0.5).run(3000).opener("CLOSED").run(500)
    assert sp1.presses(m) == 1, sp1.trace(m)
    sp1.opener("OPENING").run(5000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_held_stop_does_not_end_the_close_behind_it(sp1: Door) -> None:
    """The opener ignored the Open. The Close's STOP waits for its answer, and the Close goes out on a
    report at rest before that wait ends: the STOP must not go out into the Close's move."""
    sp1.opener("CLOSING").opener("STOPPED")
    sp1.open().run(1900).close().run(200)
    m = sp1.mark()
    sp1.opener("STOPPED").run(300)
    assert sp1.presses(m) == 1, sp1.trace(m)
    sp1.opener("CLOSING").run(5000)
    assert sp1.presses(m) == 1, sp1.trace(m)


def test_repeated_open_leaves_a_door_someone_stopped(sp1: Door) -> None:
    m = _predicted_wrong(sp1)
    sp1.open().run(300).opener("OPENING").run(300).opener("STOPPED").run(3000)
    assert sp1.presses(m) == 1, sp1.trace(m)


def test_repeated_open_goes_out_once_the_first_got_no_report(sp1: Door) -> None:
    """The opener ignored the first press."""
    m = _predicted_wrong(sp1)
    sp1.open().run(1500)
    assert sp1.presses(m) == 1, sp1.trace(m)
    sp1.run(1000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_later_stop_replaces_a_repeated_open(sp1: Door) -> None:
    """The Stop's press is all that follows: the repeated Open does not turn the door."""
    m = _predicted_wrong(sp1)
    sp1.open().stop().run(300).opener("CLOSING").run(600).opener("STOPPED").run(3000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_close_for_a_door_that_opens_after_all_has_its_closing_delay(
    sp1_delay: Door,
) -> None:
    """The Open's press should close the door, so the Close takes no press. The door opens: closing it
    then needs the delay's warning first."""
    sp1_delay.closing_delay(5).opener("STOPPED")
    m = sp1_delay.mark()
    sp1_delay.open().run(100).close().run(300).opener("OPENING").run(4000)
    assert sp1_delay.presses(m) == 1, sp1_delay.trace(m)
    sp1_delay.run(1500)
    assert sp1_delay.presses(m) == 2, sp1_delay.trace(m)


def test_stop_that_takes_no_press_leaves_the_end_to_be_learned(sp1_enc: Door) -> None:
    """A Toggle brings the door to OPEN before its first report, and the Stop behind it
    finds the door at rest: no press stopped the door there."""
    sp1_enc.opener("CLOSED").opener("OPENING").steps(10, 1).opener("STOPPED").run(5000)
    m = sp1_enc.mark()
    sp1_enc.toggle().run(100).stop().steps(12, 1, gap=150).status(0x02)
    sp1_enc.steps(1, 1).status(0x02).run(6000)
    assert sp1_enc.presses(m) == 1, sp1_enc.trace(m)
    assert "max=23" in str(sp1_enc.since(m, "save")), sp1_enc.trace(m)


def test_stop_before_the_opens_first_report_stops_the_door(sp1: Door) -> None:
    """The door still reads STOPPED, but the Open's toggle is out. The Stop waits for what it did, and
    takes the place of the Open's later toggles: one more stops the door."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(10).stop().run(600)
    assert sp1.toggles(m) == 1, sp1.trace(m)
    sp1.opener("CLOSING").run(600).opener("STOPPED").run(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


def test_move_to_the_current_position_right_after_an_open_stops_the_door(
    sp1: Door,
) -> None:
    """The Open's toggle is out, so the door is about to leave that position: as a Stop does."""
    sp1.durations(20, 20).opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(10).position(sp1.door_position).run(600)
    sp1.opener("CLOSING").run(600).opener("STOPPED").run(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


def test_stop_while_closing_toggles_again_once_it_reverses(sp1: Door) -> None:
    """A toggle while closing reverses the door; the second toggle stops it."""
    sp1.opener("OPEN").close().run(600).opener("CLOSING")
    m = sp1.mark()
    sp1.stop()
    assert sp1.toggles(m) == 1
    sp1.run(600).opener("OPENING")
    assert sp1.toggles(m) == 2
    sp1.run(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2
    assert sp1.states(m) == ["OPENING", "STOPPED"]


def test_open_from_stopped_takes_three_toggles(sp1: Door) -> None:
    """From STOPPED a toggle closes; toggling at CLOSING and again at STOPPED makes it open."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open()
    assert sp1.toggles(m) == 1
    sp1.run(600).opener("CLOSING")
    assert sp1.toggles(m) == 2
    sp1.run(600).opener("STOPPED")
    assert sp1.toggles(m) == 3
    sp1.run(600).opener("OPENING").wait(3000)
    assert sp1.toggles(m) == 3
    assert sp1.states(m) == ["CLOSING", "STOPPED", "OPENING"]


def test_sequence_follows_the_first_unconfirmed_report(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(600).status(0x04)
    assert sp1.toggles(m) == 2
    assert sp1.state == "STOPPED"


def test_sequence_expires_after_two_seconds(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(2001)
    assert sp1.logs("Door state callback expired", m)
    sp1.run(500).opener("CLOSING").run(3000)
    assert sp1.toggles(m) == 1
    assert sp1.state == "CLOSING"


def test_close_while_opening_stops_then_closes(sp1: Door) -> None:
    sp1.opener("CLOSED").open().run(600).opener("OPENING")
    m = sp1.mark()
    sp1.close()
    assert sp1.toggles(m) == 1
    sp1.run(1500).opener("STOPPED")
    assert sp1.toggles(m) == 2
    sp1.run(600).opener("CLOSING")
    assert sp1.states(m) == ["STOPPED", "CLOSING"]


def test_toggle_is_one_toggle_in_any_state(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.toggle().wait(3000)
    assert sp1.toggles(m) == 1


def test_unanswered_stop_while_closing_leaves_no_stale_toggle(sp1: Door) -> None:
    """DoorControl's wait for STOPPED and Secplus1's wait for OPENING each expire.

    Both used to arm the same timeout on the same component, so only the last armed one (DoorControl's)
    expired and Secplus1's callback stayed queued: the next OPENING, say from the wall button long
    after, sent a stray toggle.
    """
    sp1.durations(10, 10).opener("OPEN").close().run(600).opener("CLOSING").run(3000)
    sp1.position(0.9).run(300)  # both start as the STOP goes out
    assert sp1.timer_pending("door_control_expiry")
    assert sp1.timer_pending("door_state_expiry")
    sp1.run(6000)  # the STOP can be pressed a second time, with waits of its own
    assert not sp1.timer_pending("door_control_expiry")
    assert not sp1.timer_pending("door_state_expiry")
    m = sp1.mark()
    sp1.opener("OPENING").run(3000)
    assert sp1.toggles(m) == 0, sp1.trace(m)


def test_secplus1_cancel_keeps_door_controls_expiry(sp1: Door) -> None:
    """Secplus1's callbacks run on the first, unconfirmed status, DoorControl's only once it is confirmed.

    An unconfirmed OPENING ends Secplus1's stop sequence, which cancels its own expiry. With a shared
    timeout that also cancelled DoorControl's, so its wait for STOPPED never expired.
    """
    sp1.durations(10, 10).opener("OPEN").close().wait(600).opener("CLOSING").wait(3000)
    sp1.position(0.9).run(300)
    sp1.status(0x01)
    # Secplus1 cancelled its own expiry and left DoorControl's
    assert not sp1.timer_pending("door_state_expiry")
    assert sp1.timer_pending("door_control_expiry")
    sp1.wait(3000)
    assert not sp1.timer_pending("door_control_expiry")


def test_secplus1_position_while_closing_resumes(sp1: Door) -> None:
    sp1.durations(10, 10).opener("OPEN").close().wait(600).opener("CLOSING")
    sp1.wait(3000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING and again to STOPPED; the move must wait through
    # OPENING and go out at STOPPED
    sp1.position(0.9).wait(600).opener("OPENING").wait(600).opener("STOPPED").wait(600)
    assert sp1.logs("Moving to position 0.90", m), sp1.trace(m)


def test_secplus1_second_stop_while_the_first_reverses(sp1: Door) -> None:
    sp1.opener("OPEN").close().run(600).opener("CLOSING").wait(2000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING, then toggles again to stop; a Stop pressed at OPENING
    # is the same STOP, so it must not add a third toggle that restarts the door
    sp1.stop().run(600).opener("OPENING").stop().run(600).opener("STOPPED").wait(3000)
    assert sp1.presses(m) == 2, sp1.trace(m)


def test_secplus1_close_cancels_the_open_sequence(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    # Open from STOPPED toggles at CLOSING and again at STOPPED. A Close at CLOSING sends nothing
    # (the door is already closing), so the toggle the Open still had queued for STOPPED is stale
    sp1.open().run(600).opener("CLOSING").close()
    assert sp1.toggles(m) == 2
    sp1.run(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


@pytest.mark.parametrize(
    ("resp", "state"),
    [
        (0x00, "STOPPED"),
        (0x06, "STOPPED"),
        (0x02, "OPEN"),
        (0x52, "OPEN"),
        (0x05, "CLOSED"),
        (0x45, "CLOSED"),
        (0x01, "OPENING"),
        (0x04, "CLOSING"),
    ],
)
def test_status_low_bits_set_the_state(sp1: Door, resp: int, state: str) -> None:
    """#171: the low three bits of a QUERY_DOOR_STATUS response are the door state; the upper bits
    are ignored (except 0x51 and 0xB1, closed at rest)."""
    sp1.status(resp).status(resp)
    assert sp1.state == state, sp1.trace()


@pytest.mark.parametrize("resp", [0x03, 0x07, 0x43])
def test_status_with_no_door_state_is_ignored(sp1: Door, resp: int) -> None:
    """#171: low bits 0x3 and 0x7 are no door state; the report changes nothing."""
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.status(resp).status(resp)
    assert sp1.states(m) == []
    assert sp1.state == "CLOSED"


def test_open_while_closing_is_one_toggle(sp1: Door) -> None:
    """#171: a toggle while closing reverses the door, so Open from CLOSING is one toggle."""
    sp1.opener("OPEN").close().run(600).opener("CLOSING").wait(3000)
    m = sp1.mark()
    sp1.open().run(600).opener("OPENING").wait(3000)
    assert sp1.toggles(m) == 1, sp1.trace(m)
    assert sp1.state == "OPENING"


def test_open_at_open_sends_no_toggle(sp1: Door) -> None:
    """#171: with one button a toggle at OPEN would close the door; Open there sends nothing."""
    sp1.opener("OPEN")
    m = sp1.mark()
    sp1.open().wait(3000)
    assert sp1.toggles(m) == 0, sp1.trace(m)


def test_close_at_closed_sends_no_toggle(sp1: Door) -> None:
    """#171: a CLOSE reaching Secplus1 at CLOSED (an obstruction sensor makes DoorControl send
    CLOSE, #298) must not toggle, which would open the door."""
    sp1.obstruction_sensor().opener("CLOSED")
    m = sp1.mark()
    sp1.close().wait(3000)
    assert sp1.toggles(m) == 0, sp1.trace(m)


def test_close_from_stopped_with_obstruction_sensor_is_one_toggle(sp1: Door) -> None:
    """#171: from STOPPED the toggle closes, so a CLOSE there is one toggle."""
    sp1.obstruction_sensor().opener("STOPPED")
    m = sp1.mark()
    sp1.close().wait(600).opener("CLOSING").wait(3000)
    assert sp1.toggles(m) == 1, sp1.trace(m)
    assert sp1.state == "CLOSING"


def test_door_moving_expires_without_a_status_reply(sp1: Door) -> None:
    """#723: with a 0x37 wall panel the opener never answers ratgdo's status query, so nothing
    reports the door at rest after a toggle. door_moving must still expire once the door would
    have finished travelling; otherwise ratgdo injects a status query after every panel poll,
    stalling the bus, until a reboot.
    """
    sp1.panel_0x37().durations(15, 15).status(0x05)
    m = sp1.mark()
    sp1.toggle()
    assert sp1.door_moving, sp1.trace(m)
    sp1.wait(120_000)
    assert not sp1.door_moving, sp1.trace(m)


def test_door_moving_lasts_while_the_door_reports_moving(sp1: Door) -> None:
    """#723: each OPENING or CLOSING report restarts the 100 s expiry, so a slow door that keeps
    reporting motion is still polled every panel poll; the flag expires 100 s after the last one.
    """
    sp1.panel_0x37().durations(90, 90).status(0x05)
    m = sp1.mark()
    sp1.toggle()
    for _ in range(22):
        sp1.wait(5000).status(0x01)
    assert sp1.door_moving, sp1.trace(m)
    sp1.wait(99_000)
    assert sp1.door_moving, sp1.trace(m)
    sp1.wait(1000)
    assert not sp1.door_moving, sp1.trace(m)


def test_secplus1_toggle_replaces_the_open_sequence(sp1: Door) -> None:
    """A Toggle reaches the opener as its own press: the toggle the Open still had queued for
    STOPPED is stale and must not follow it.
    """
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(600).opener("CLOSING").run(600).toggle()
    assert sp1.toggles(m) == 3, sp1.trace(m)
    sp1.run(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 3, sp1.trace(m)


def test_secplus1_toggle_takes_over_the_unsent_press_of_the_open_sequence(
    sp1: Door,
) -> None:
    """A Toggle while the Open's second press still waits is that press: two go out, and none
    follows once the door reports STOPPED."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().run(300).opener("CLOSING").toggle().run(1500)
    assert sp1.presses(m) == 2, sp1.trace(m)
    sp1.opener("STOPPED").run(3000)
    assert sp1.presses(m) == 2, sp1.trace(m)


# Wall panel search and emulation (Secplus1Panel, started by sync() after boot)


def test_wall_panel_emulation_starts_when_no_panel_shows_up(sp1: Door) -> None:
    m = sp1.mark()
    sp1.start_wall_panel_search().wait(34000)
    assert not sp1.emulating
    assert sp1.timer_pending("wall_panel_emulation")
    # Polled every 2 s: the first check past 35 s switches over, and the next one starts sending
    sp1.wait(2000)
    assert sp1.emulating
    assert sp1.sent(m) == []
    sp1.wait(2000 + 250 * 20)
    assert sp1.sent(m) == EMULATION_BURST + EMULATION_POLLS * 2, sp1.trace(m)


def test_forced_wall_panel_emulation_skips_the_search(sp1_forced: Door) -> None:
    """emulate_wall_panel: always starts emulating at once instead of after the 35 s search."""
    m = sp1_forced.mark()
    sp1_forced.start_wall_panel_search()
    assert sp1_forced.emulating
    sp1_forced.wait(2000 + 250 * 20)
    assert sp1_forced.sent(m) == EMULATION_BURST + EMULATION_POLLS * 2, (
        sp1_forced.trace(m)
    )


def test_wall_panel_polls_are_found_without_emulation(sp1: Door) -> None:
    """A panel's polls give ratgdo the light state from the opener's answers, so no emulation."""
    m = sp1.mark()
    sp1.start_wall_panel_search().wait(5000)
    sp1.other_status(LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    sp1.wait(60000)
    assert not sp1.emulating
    assert sp1.sent(m) == []


def test_wall_panel_startup_holds_off_emulation(sp1: Door) -> None:
    """A panel powering up sends 0x31 bytes; the search then stops without emulating."""
    m = sp1.mark()
    sp1.start_wall_panel_search().wait(9000).rx(0x31, 0x31)
    assert sp1.logs("Wall panel detected", m)
    sp1.wait(60000)
    assert not sp1.timer_pending("wall_panel_emulation")
    assert not sp1.emulating
    assert sp1.sent(m) == []


def test_a_stray_release_does_not_end_the_emulation(sp1: Door) -> None:
    """A panel powering up sends the byte of a button release, but it no longer counts once ratgdo
    stands in for the panel."""
    sp1.start_wall_panel_search().run(40_000)
    assert sp1.emulating
    sp1.rx(DOOR_RELEASE)
    assert sp1.emulating


def test_0x37_poll_injects_a_status_query(sp1: Door) -> None:
    """Behind a 0x37 panel ratgdo asks for the door status itself, at most every 10 s at rest."""
    sp1.wait(10000)
    m = sp1.mark()
    sp1.rx(0x37)
    assert sp1.sent(m) == ["38"]
    sp1.wait(1000).rx(0x37)
    assert sp1.sent(m) == ["38"]
    sp1.wait(9500).rx(0x37)
    assert sp1.sent(m) == ["38", "38"]


def test_0x37_polls_keep_asking_what_a_stop_did_after_an_open_report(sp1: Door) -> None:
    """The opener can report OPEN before it acts on the Stop's press, which then closes the door."""
    sp1.panel_0x37().status(0x01).stop()
    sp1.run(300).status(0x02).run(700)
    m = sp1.mark()
    sp1.rx(0x37).status(0x04).run(1200)
    # The second 38 is asked ahead of the press, which goes out without an answer too
    assert sp1.sent(m) == ["38", "38", "30", "31"], sp1.trace(m)


LIGHT_OFF = 0x00  # answers QUERY_OTHER_STATUS, as LIGHT_ON


def _sent_at(sp1: Door, mark: int, start: int) -> list[tuple[int, str]]:
    """Each byte the real transmit queue wrote to the bus since mark (see run()), with when it
    went out, from start, counted across the millis() rollover."""
    return [((e.t - start) % 2**32, e.text) for e in sp1.since(mark, "sent")]


# A light press and its two releases, 250 and 500 ms after it
PRESS_AND_RELEASES = [(0, "32"), (250, "33"), (500, "33")]
# Two of them, the second press LIGHT_PRESS_SPACING (750 ms) after the first
TWO_PRESSES = [
    *PRESS_AND_RELEASES,
    *[(t + 750, byte) for t, byte in PRESS_AND_RELEASES],
]


def test_light_press_is_followed_by_two_releases(sp1: Door) -> None:
    """A single release lets some openers turn the light back about a second later; a wall panel
    keeps sending the release, so ratgdo sends it twice."""
    sp1.other_status(LIGHT_OFF)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).run(1000)
    assert _sent_at(sp1, m, start) == PRESS_AND_RELEASES, sp1.trace(m)


@pytest.mark.parametrize("on", [True, False])
def test_light_command_before_the_state_is_known_sends_nothing(
    sp1: Door, on: bool
) -> None:
    """The button only toggles: a press could do the opposite."""
    sp1.light(on).run(5000)
    assert not sp1.sent()


@pytest.mark.parametrize("uptime", [100_000, 2**16 - 1000], ids=["", "16_bits_wrap"])
def test_light_status_settles_before_it_is_published(sp1: Door, uptime: int) -> None:
    """The opener's light status bounces while the light toggles. Polls within 2 s of the last
    light byte (the second release, 500 ms after the press) are not published; the first one
    after it is, without waiting for a second. The byte's time is kept in 16 bits."""
    sp1.set_now(uptime).other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(501)
    for answer in (LIGHT_ON, LIGHT_ON, LIGHT_OFF, LIGHT_OFF, LIGHT_ON, LIGHT_ON):
        sp1.run(300).rx(QUERY_OTHER_STATUS, answer)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    sp1.run(300).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


@pytest.mark.parametrize(("second", "presses"), [(True, 1), (False, 2)])
def test_light_command_while_settling(sp1: Door, second: bool, presses: int) -> None:
    """Inside the settle window the state asked for counts: a retried ON must not toggle the
    light back off, and OFF right after ON turns it back off."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(300).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    sp1.run(700).light(second).run(2000)
    assert sp1.sent(m).count("32") == presses, sp1.trace(m)


def test_light_on_then_off_before_the_press_goes_out_sends_nothing(sp1: Door) -> None:
    """Last press wins: OFF while ON's press waits cancels it, since two presses back to back read
    as one held press and leave the light on. The light stays off, so another OFF sends nothing."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).light(False).run(1000).light(False).run(1000)
    assert sp1.transmits(m) == ["TOGGLE_LIGHT_PRESS"], sp1.trace(m)
    assert sp1.sent(m) == [], sp1.trace(m)


def test_light_status_after_a_cancelled_press_is_not_held(sp1: Door) -> None:
    """A cancelled press goes nowhere, so the polls after it are not held: a
    wall button press meanwhile is published once two polls confirm it."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).light(False).wait(300)
    sp1.other_status(LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


def test_light_on_off_on_before_the_press_goes_out_sends_one_press(sp1: Door) -> None:
    """A third request before the press goes out sends the press after all, with its releases."""
    sp1.other_status(LIGHT_OFF)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).light(False).light(True).run(1000)
    assert _sent_at(sp1, m, start) == PRESS_AND_RELEASES, sp1.trace(m)


def test_light_off_after_the_on_press_went_out_sends_a_second_press(sp1: Door) -> None:
    """Only a press still waiting is cancelled: once ON's press is out, OFF is a press of its own,
    due LIGHT_PRESS_SPACING (750 ms) after the first press, after its releases."""
    sp1.other_status(LIGHT_OFF)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).run(100).light(False).run(2000)
    assert _sent_at(sp1, m, start) == TWO_PRESSES, sp1.trace(m)


@pytest.mark.parametrize("off_after", [100, 300])
def test_light_off_soon_after_on_waits_for_the_on_releases(
    sp1: Door, off_after: int
) -> None:
    """The queue sends by due time: OFF's press must not go out ahead of ON's two releases, or the
    opener sees two presses back to back, or a press with the single release some openers revert."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(off_after).light(False).run(3000)
    assert sp1.sent(m) == ["32", "33", "33", "32", "33", "33"], sp1.trace(m)


def test_light_press_goes_out_after_24_days_of_uptime(sp1: Door) -> None:
    """A light press is queued due now: past 2**31 ms (about 24.8 days) of uptime a due time of 0
    reads as the future, and the press would wait weeks."""
    sp1.set_now(2**31 + 1000)
    sp1.other_status(LIGHT_OFF)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).run(1000)
    assert _sent_at(sp1, m, start) == PRESS_AND_RELEASES, sp1.trace(m)


def test_light_press_goes_out_when_the_last_light_byte_is_24_days_old(
    sp1: Door,
) -> None:
    """A light byte whose status never confirmed is still the last one sent: 2**31 ms (about 24.8
    days) later the next press goes out at once, not queued about 24.8 days ahead."""
    sp1.other_status(LIGHT_OFF)
    sp1.light(True).run(1000)
    sp1.set_now(sp1.now + 2**31 + 1000)
    m, start = sp1.mark(), sp1.now
    sp1.light(False).run(1000)
    assert _sent_at(sp1, m, start) == PRESS_AND_RELEASES, sp1.trace(m)


def test_unconfirmed_light_byte_does_not_hold_light_again_2_32_ms_later(
    sp1: Door,
) -> None:
    """The time since a light byte whose status never confirmed wraps back to 0 every 2**32 ms
    (about 49.7 days). Once its settle window has passed it is over: 100 ms past the wrap a poll
    is published, and a new press goes out at once instead of LIGHT_PRESS_SPACING after it."""
    sp1.other_status(LIGHT_OFF)
    start = sp1.now
    sp1.light(True).run(3000)
    # 2**32 ms on, 100 ms after the last release (sent 500 ms after the press)
    sp1.set_now((start + 500 + 100 + 2**32) % 2**32)
    m, at = sp1.mark(), sp1.now
    sp1.rx(QUERY_OTHER_STATUS, LIGHT_OFF)
    assert sp1.reports(m, "light") == ["light OFF"], sp1.trace(m)
    sp1.light(True).run(1000)
    assert _sent_at(sp1, m, at) == PRESS_AND_RELEASES, sp1.trace(m)


def test_unconfirmed_light_byte_does_not_space_a_press_again_2_32_ms_later(
    sp1: Door,
) -> None:
    """Nor does it space the next press: 100 ms past the wrap, with no poll between, a press goes
    out at once instead of LIGHT_PRESS_SPACING after the old light byte."""
    sp1.other_status(LIGHT_OFF)
    start = sp1.now
    sp1.light(True).run(3000)
    # 2**32 ms on, 100 ms after the last release (sent 500 ms after the press)
    sp1.set_now((start + 500 + 100 + 2**32) % 2**32)
    m, at = sp1.mark(), sp1.now
    sp1.light(False).run(1000)
    assert _sent_at(sp1, m, at) == PRESS_AND_RELEASES, sp1.trace(m)


def test_light_press_sent_at_millis_zero_still_spaces_the_next(sp1: Door) -> None:
    """A light press that goes out at millis() 0, just after the rollover, is still a light byte
    sent: OFF 100 ms later waits LIGHT_PRESS_SPACING for its releases like any other."""
    sp1.set_now(2**32 - 1000)
    sp1.other_status(LIGHT_OFF)
    sp1.wait(1000)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).run(100).light(False).run(2000)
    assert start == 0
    assert _sent_at(sp1, m, start) == TWO_PRESSES, sp1.trace(m)


def _emulated_panel(sp1: Door) -> Door:
    """No wall panel: the 35 s search ends in emulation, which sends its startup burst; the opener
    then answers a light poll with the light off. Queued bytes go out only in emulation slots."""
    sp1.start_wall_panel_search().run(36000 + 2000 + 250 * len(EMULATION_BURST) + 10)
    assert sp1.emulating
    return sp1.other_status(LIGHT_OFF)


def _panel_0x37(sp1: Door) -> Door:
    """A 0x37 wall panel, whose single status reports are taken, with the light off."""
    return sp1.panel_0x37().other_status(LIGHT_OFF)


def test_light_press_and_releases_go_out_in_emulation_slots(sp1: Door) -> None:
    """While ratgdo emulates the wall panel, the light press and its two releases go out in the
    emulation's 250 ms slots in place of a poll, 250 and 500 ms apart, and nothing between them."""
    _emulated_panel(sp1)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).run(2000)
    sent = _sent_at(sp1, m, start)
    first = sent[0][0]
    assert [(t - first, byte) for t, byte in sent[:3]] == PRESS_AND_RELEASES, sp1.trace(
        m
    )
    assert [(t - first) % 250 for t, _ in sent] == [0] * len(sent), sp1.trace(m)


@pytest.mark.parametrize(
    ("actions", "presses"), [((True, False), 0), ((True, False, True), 1)]
)
def test_light_press_cancelled_before_its_emulation_slot(
    sp1: Door, actions: tuple[bool, ...], presses: int
) -> None:
    """Last press wins under emulation too: ON then OFF before the next slot sends nothing, and a
    third request sends the one press after all, with its two releases."""
    _emulated_panel(sp1)
    m = sp1.mark()
    for action in actions:
        sp1.light(action).run(10)
    sp1.run(3000)
    light_bytes = [b for b in sp1.sent(m) if b in ("32", "33")]
    assert light_bytes == ["32", "33", "33"] * presses, sp1.trace(m)


def _light_off(sp1: Door) -> Door:
    """A wall panel polling, with the light off: queued bytes go out as soon as the bus allows."""
    return sp1.other_status(LIGHT_OFF)


@pytest.mark.parametrize("panel", [_emulated_panel, _light_off])
def test_cancelled_light_press_does_not_delay_a_door_press(
    sp1: Door, panel: Callable[[Door], Door]
) -> None:
    """A cancelled light press does not hold up the door press asked for after it: that goes out in
    the same emulation slot (250 ms apart) or at once, not a slot later."""
    panel(sp1)
    m, start = sp1.mark(), sp1.now
    sp1.light(True).light(False).toggle().run(1000)
    first_time, first_byte = _sent_at(sp1, m, start)[0]
    assert first_byte == "30", sp1.trace(m)
    assert first_time < 250, sp1.trace(m)
    assert "32" not in sp1.sent(m), sp1.trace(m)


def test_cancelled_light_press_does_not_take_an_emulation_slot_before_loop(
    sp1: Door,
) -> None:
    """The emulation's slot timer can fire before loop() has run since the light press was
    cancelled: the slot sends the door press."""
    _emulated_panel(sp1)
    m = sp1.mark()
    # wait() runs the timers but not loop()
    sp1.light(True).light(False).toggle().wait(250)
    assert sp1.sent(m) == ["30"], sp1.trace(m)


@pytest.mark.parametrize("loop_ms", [0, 100])
def test_cancelled_light_press_keeps_the_0x37_lock_press_gate(
    sp1: Door, loop_ms: int
) -> None:
    """Behind a 0x37 panel a lock press goes out only in answer to the panel's 0x37 poll. A
    light press cancelled ahead of it sends nothing: loop() does not send
    the lock press between polls, and the next 0x37 poll sends it, not a door status query."""
    _panel_0x37(sp1)
    m = sp1.mark()
    sp1.light(True).light(False).toggle_lock().run(loop_ms)
    assert sp1.sent(m) == [], sp1.trace(m)
    sp1.rx(0x37)
    assert sp1.sent(m) == ["34"], sp1.trace(m)


@pytest.mark.parametrize("panel", [_emulated_panel, _panel_0x37])
def test_light_status_settles_with_no_panel_or_a_0x37_panel(
    sp1: Door, panel: Callable[[Door], Door]
) -> None:
    """Polled light status bouncing in the settle window does not flip the light, emulating the
    wall panel or behind a 0x37 panel; the first reading after it is published."""
    panel(sp1)
    m = sp1.mark()
    sp1.light(True).run(100)
    for answer in (LIGHT_OFF, LIGHT_ON, LIGHT_OFF, LIGHT_ON, LIGHT_OFF, LIGHT_OFF):
        sp1.run(300).rx(QUERY_OTHER_STATUS, answer)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    sp1.run(1000).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


@pytest.mark.parametrize(("before", "action"), [(LIGHT_ON, False), (LIGHT_OFF, True)])
def test_light_press_echo_is_not_motion(sp1: Door, before: int, action: bool) -> None:
    """On ESP32 ratgdo reads back its own light press; that is not a motion event."""
    sp1.other_status(before)
    m = sp1.mark()
    sp1.light(action).run(1).rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == [], sp1.trace(m)


def test_light_press_from_the_panel_is_motion(sp1: Door) -> None:
    """A light press ratgdo did not send, with the light off, is motion (or the panel button)."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == ["motion DETECTED"], sp1.trace(m)


def test_panel_light_press_after_the_echo_is_motion(sp1: Door) -> None:
    """Only the echo of ratgdo's own press is dropped: a panel press read after it, while the
    light status is still settling, is motion."""
    sp1.other_status(LIGHT_ON)
    m = sp1.mark()
    sp1.light(False).run(1).rx(LIGHT_PRESS).run(999).rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == ["motion DETECTED"], sp1.trace(m)


def test_panel_light_press_with_the_light_on_is_no_motion(sp1: Door) -> None:
    """Motion only turns the light on, so this is someone at the button turning it off."""
    sp1.other_status(LIGHT_ON)
    m = sp1.mark()
    sp1.rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == [], sp1.trace(m)


def test_door_press_echo_is_not_the_wall_button(sp1: Door) -> None:
    """On ESP32 ratgdo reads back its own door press and release too (#838)."""
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.open().run(1).rx(DOOR_PRESS).run(500).rx(DOOR_RELEASE)
    assert sp1.sent(m) == ["30", "31"], sp1.trace(m)
    assert sp1.reports(m, "button") == [], sp1.trace(m)


def test_panel_door_press_after_the_echoes_is_the_wall_button(sp1: Door) -> None:
    sp1.opener("CLOSED").open().run(1).rx(DOOR_PRESS).run(500).rx(DOOR_RELEASE)
    m = sp1.mark()
    sp1.rx(DOOR_PRESS).run(500).rx(DOOR_RELEASE)
    assert sp1.reports(m, "button") == ["button PRESSED", "button RELEASED"]


def test_an_esp8266_reports_the_panels_door_press_after_its_own(sp1_echo: Door) -> None:
    """Its reader drops the echoes of ratgdo's press, so the next press read is the panel's."""
    sp1_echo.opener("CLOSED")
    m = sp1_echo.mark()
    sp1_echo.open().run(1).rx(DOOR_PRESS).run(600)
    assert sp1_echo.sent(m) == ["30", "31"], sp1_echo.trace(m)
    sp1_echo.rx(DOOR_RELEASE)
    assert sp1_echo.reports(m, "button") == ["button PRESSED", "button RELEASED"]


def test_retried_light_on_while_the_press_waits_sends_one_toggle(sp1: Door) -> None:
    """A busy bus holds the press past the settle window: the old state polled meanwhile must not
    undo the state asked for, or a retried ON queues a second press that turns the light back off."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(2100, busy=True).rx(QUERY_OTHER_STATUS, LIGHT_OFF).run(
        300, busy=True
    ).rx(QUERY_OTHER_STATUS, LIGHT_OFF)
    sp1.light(True)
    # One press and its releases go out; the settle window runs from the last release (500 ms
    # after the press), and the opener's ON is published after it
    sp1.run(300).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    sp1.run(2300).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    assert sp1.sent(m) == ["32", "33", "33"], sp1.trace(m)


def test_light_releases_held_by_a_busy_bus_keep_the_state_asked_for(sp1: Door) -> None:
    """The press goes out but a busy bus holds its releases past 2 s: polls of the old state
    meanwhile are still held, so a retried ON sends nothing and the light ends on."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(1).run(2500, busy=True)
    sp1.other_status(LIGHT_OFF)
    sp1.light(True).run(2000)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    assert sp1.sent(m) == ["32", "33", "33"], sp1.trace(m)


def test_first_light_status_after_settling_is_published(sp1: Door) -> None:
    """A reading after the window that differs from the last held one is published at once. The
    window runs 2 s from the second release, which goes out 500 ms after the press."""
    sp1.other_status(LIGHT_OFF)
    m = sp1.mark()
    sp1.light(True).run(2400).rx(QUERY_OTHER_STATUS, LIGHT_OFF)
    sp1.run(200).rx(QUERY_OTHER_STATUS, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    # Back to two polls to confirm a change
    sp1.run(300).rx(QUERY_OTHER_STATUS, LIGHT_OFF)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    sp1.run(300).rx(QUERY_OTHER_STATUS, LIGHT_OFF)
    assert sp1.reports(m, "light") == ["light ON", "light OFF"], sp1.trace(m)


def test_light_status_is_published_after_boot(sp1: Door) -> None:
    """No light byte has gone out yet, so the first polls are not held back."""
    m = sp1.mark()
    sp1.other_status(LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"]


# Polls that ratgdo did not send, enough to tell of a late panel
LATE_PANEL_POLLS = 5

# What the opener answers each poll with: door closed, beam clear, light on
OPENER_ANSWERS = {"38": 0x05, "39": 0x00, "3A": 0x5C}


def _answer(sp1: Door, mark: int, answers: dict[str, int] = OPENER_ANSWERS) -> None:
    """Read back what ratgdo sent since mark, with the opener's answers."""
    for byte in sp1.sent(mark):
        sp1.rx(int(byte, 16), answers.get(byte, 0))


def _bus(
    sp1: Door, ms: int, panel: bool, answers: dict[str, int] = OPENER_ANSWERS
) -> Door:
    """Run the bus for `ms`: ratgdo hears each of its own polls with the opener's answer, as on the
    one-wire line, and a standard (889LM style) panel, when on, polls 38, 3A, 39 in between."""
    for i in range(ms // 250):
        m = sp1.mark()
        _answer(sp1.wait(125), m, answers)
        if panel:
            poll = EMULATION_POLLS[i % 3]
            sp1.rx(int(poll, 16), answers[poll])
        m = sp1.mark()
        _answer(sp1.wait(125), m, answers)
    return sp1


def _emulating(sp1: Door) -> None:
    """No panel in the 35 s search: ratgdo emulates one, its startup burst sent."""
    sp1.start_wall_panel_search().wait(36000)
    _bus(sp1, 8000, panel=False)


def test_wall_panel_booting_after_the_search_stops_emulation(sp1: Door) -> None:
    """Power comes back to the whole garage and the 889LM takes longer than ratgdo's 35 s search to
    boot, so ratgdo is emulating when the panel starts polling. Its polls, which ratgdo did
    not send, show a panel is there: emulation stops and stays off."""
    _emulating(sp1)
    assert sp1.emulating
    _bus(sp1, 5000, panel=True)
    m = sp1.mark()
    _bus(sp1, 60000, panel=True)
    assert not sp1.emulating
    assert sp1.sent(m) == [], sp1.trace(m)


def test_late_wall_panel_leaves_the_shown_states_alone(sp1: Door) -> None:
    """Handing over to the panel is internal: the door and light keep what they show."""
    _emulating(sp1)
    m = sp1.mark()
    _bus(sp1, 10000, panel=True)
    assert not sp1.emulating
    assert sp1.reports(m, "door") == [], sp1.trace(m)
    assert set(sp1.reports(m, "light")) == {"light ON"}, sp1.trace(m)


def test_late_wall_panel_is_noticed_through_collisions(sp1: Door) -> None:
    """Every third of ratgdo's polls collides with one of the panel's, and both are lost."""
    _emulating(sp1)
    for _ in range(8):
        _bus(sp1.wait(250), 500, panel=True)
    assert not sp1.emulating


def test_late_0x37_wall_panel_stops_emulation(sp1: Door) -> None:
    """ratgdo never sends 0x37 itself: every one is the panel's."""
    _emulating(sp1)
    for _ in range(12):
        _bus(sp1, 250, panel=False)
        sp1.rx(0x37, 0x00)
    assert not sp1.emulating


def test_emulation_goes_on_with_no_wall_panel(sp1: Door) -> None:
    """ratgdo's own polls read back, and the ones a door command adds, are not a panel's."""
    sp1.start_wall_panel_search().wait(36000)
    _bus(sp1, 20000, panel=False)
    sp1.toggle()
    _bus(sp1, 20000, panel=False)
    assert sp1.emulating


def test_a_few_stray_polls_keep_emulation_going(sp1: Door) -> None:
    """One noise byte read as a poll every second for a minute is no panel."""
    sp1.start_wall_panel_search().wait(36000)
    for _ in range(60):
        _bus(sp1, 1000, panel=False)
        sp1.rx(0x39, 0x00)
    assert sp1.emulating


@pytest.mark.parametrize("before_slot", range(0, 250, 10))
def test_stray_0x37_before_a_slot_keeps_emulation_going(
    sp1: Door, before_slot: int
) -> None:
    """The door moves, and a stray 0x37 comes once a second, just before a poll goes out; what ratgdo
    sent since is read back after that. Its own polls ask for the door status, so it sends no query
    for the 0x37."""
    answers = OPENER_ANSWERS | {"38": SECPLUS1_STATUS["OPENING"]}

    sp1.start_wall_panel_search().wait(36000)
    _bus(sp1, 8000, panel=False, answers=answers)
    sp1.wait(250 - before_slot)
    for _ in range(20):
        mark = sp1.mark()
        sp1.rx(0x37, 0x00)
        _answer(sp1.wait(before_slot), mark, answers)
        _bus(sp1, 750, panel=False, answers=answers)
        sp1.wait(250 - before_slot)
    assert sp1.emulating


def test_a_lock_press_goes_out_in_its_slot_after_a_stray_0x37(sp1: Door) -> None:
    _emulating(sp1)
    sp1.toggle_lock()
    m = sp1.mark()
    sp1.rx(0x37, 0x00)
    assert sp1.sent(m) == [], sp1.trace(m)
    sp1.wait(250)
    assert sp1.sent(m) == ["34"], sp1.trace(m)


# Each poll on the wire, with the opener's answer
ANSWERED = {poll: f"{poll}{answer:02X}" for poll, answer in OPENER_ANSWERS.items()}


def _esp8266_bus(sp1_echo: Door, ms: int, panel: list[str]) -> None:
    """Each byte goes through the ESP8266's packet reader: ratgdo's own with the opener's answer, then
    the panel's next poll."""
    for i in range(ms // 250):
        m = sp1_echo.mark()
        sp1_echo.wait(250)
        for byte in sp1_echo.sent(m):
            sp1_echo.expect_echo(int(byte, 16))
            sp1_echo.uart(*bytes.fromhex(ANSWERED.get(byte, byte)))
        for poll in panel[i % 3 : i % 3 + 1]:
            sp1_echo.uart(int(poll, 16), OPENER_ANSWERS[poll])
        while packet := sp1_echo.read():
            sp1_echo.rx(*bytes.fromhex(packet.replace(".", "")))


@pytest.mark.parametrize("first", range(3))
def test_an_esp8266_notices_a_late_panel_too(sp1_echo: Door, first: int) -> None:
    """It drops the echoes of ratgdo's presses, but reads its polls back like an ESP32. The panel's
    polls can be the same as ratgdo's in each slot."""
    sp1_echo.start_wall_panel_search().wait(36000)
    _esp8266_bus(sp1_echo, 20000, panel=[])
    assert sp1_echo.emulating
    _esp8266_bus(
        sp1_echo, 5000, panel=EMULATION_POLLS[first:] + EMULATION_POLLS[:first]
    )
    assert not sp1_echo.emulating


def test_polls_from_before_a_sync_do_not_count(sp1: Door) -> None:
    _emulating(sp1)
    for _ in range(LATE_PANEL_POLLS - 1):
        sp1.rx(0x39, 0x00)
    sp1.start_wall_panel_search().wait(36000)
    sp1.rx(0x39, 0x00)
    assert sp1.emulating


def test_an_echo_is_ratgdos_own_after_a_cancelled_press(sp1: Door) -> None:
    """The cancelled press is dropped between a poll and its echo."""
    _emulating(sp1)
    for _ in range(12):
        m = sp1.mark()
        sp1.wait(250)
        polls = sp1.sent(m)
        sp1.toggle_light().toggle_light().run(1)
        assert sp1.sent(m) == polls, sp1.trace(m)
        _answer(sp1, m)
    assert sp1.emulating


def test_open_and_stop_go_out_after_a_late_panel_took_over(sp1: Door) -> None:
    """The door state stays known through the handover."""
    _emulating(sp1)
    for _ in range(LATE_PANEL_POLLS):
        sp1.rx(0x37, 0x00)
    assert not sp1.emulating
    m = sp1.mark()
    sp1.open().run(1000)
    sp1.opener("OPENING")
    sp1.stop().run(1000)
    assert sp1.sent(m).count("30") == 2, sp1.trace(m)


# A wall panel that disappears has a wiring problem: ratgdo never takes over from it


def _panel_from_boot(sp1: Door) -> None:
    sp1.start_wall_panel_search()
    _bus(sp1, 6000, panel=True)


def _panel_starting(sp1: Door) -> None:
    sp1.start_wall_panel_search().wait(5000).rx(0x31, 0x00)


def _late_panel(sp1: Door) -> None:
    _emulating(sp1)
    _bus(sp1, 6000, panel=True)


@pytest.mark.parametrize("see_panel", [_panel_from_boot, _panel_starting, _late_panel])
def test_no_emulation_after_the_panel_goes_silent(
    sp1: Door, see_panel: Callable[[Door], None]
) -> None:
    """Nor does a Sync start it."""
    see_panel(sp1)
    m = sp1.mark()
    sp1.wait(120000)
    assert not sp1.emulating
    sp1.start_wall_panel_search().wait(120000)
    assert not sp1.emulating
    assert sp1.sent(m) == [], sp1.trace(m)


def test_sync_reads_the_states_again_from_the_panel(sp1: Door) -> None:
    _late_panel(sp1)
    sp1.start_wall_panel_search()
    _bus(sp1, 2000, panel=True)
    m = sp1.mark()
    sp1.open().run(1000)
    assert "30" in sp1.sent(m), sp1.trace(m)


def test_ratgdos_own_presses_in_the_search_are_no_panel(sp1: Door) -> None:
    """The ESP32 reads its own press, release and status query back, answered by the opener."""
    sp1.start_wall_panel_search()
    m = sp1.mark()
    for _ in range(2):
        sp1.toggle()
        for _ in range(20):
            n = sp1.mark()
            _answer(sp1.run(100), n)
    assert {"30", "31", "38"} <= set(sp1.sent(m)), sp1.trace(m)
    sp1.wait(36000)
    assert sp1.emulating


def test_forced_emulation_ignores_a_start_byte(sp1_forced: Door) -> None:
    """0x31, what a panel sends as it starts, is read after boot but before the first Sync."""
    sp1_forced.rx(0x31, 0x00).start_wall_panel_search().wait(4000)
    assert sp1_forced.emulating


def test_forced_emulation_ignores_other_polls(sp1_forced: Door) -> None:
    """emulate_wall_panel: always says there is no wall panel."""
    sp1_forced.start_wall_panel_search().wait(4000)
    _bus(sp1_forced, 10000, panel=True)
    assert sp1_forced.emulating


def test_never_emulates_without_a_panel(sp1_never: Door) -> None:
    m = sp1_never.mark()
    sp1_never.start_wall_panel_search().wait(120000)
    sp1_never.start_wall_panel_search().wait(120000)
    assert not sp1_never.emulating
    assert sp1_never.sent(m) == [], sp1_never.trace(m)


def test_never_emulating_works_with_a_panel(sp1_never: Door) -> None:
    sp1_never.start_wall_panel_search()
    _bus(sp1_never, 6000, panel=True)
    m = sp1_never.mark()
    sp1_never.open().run(1000)
    assert sp1_never.sent(m).count("30") == 1, sp1_never.trace(m)


def _obstruction_polls(sp1: Door, mark: int) -> list[int]:
    """When each 0x39 poll went out since mark."""
    return [t for t, byte in _sent_at(sp1, mark, 0) if byte == "39"]


def test_emulated_panel_asks_for_obstruction_every_750ms(sp1_forced: Door) -> None:
    """Once its startup burst is over, the emulated panel polls 38, 3A, 39 every 250 ms: with
    nothing queued, the opener answers 0x39 once a 750 ms poll cycle."""
    sp1_forced.start_wall_panel_search().wait(10000)
    m = sp1_forced.mark()
    sp1_forced.wait(3750)
    polls = _obstruction_polls(sp1_forced, m)
    assert len(polls) >= 4
    assert {b - a for a, b in pairwise(polls)} == {750}


def test_queued_toggle_delays_the_obstruction_poll_within_the_fresh_window(
    sp1_forced: Door,
) -> None:
    """A door toggle's bytes (press, release, status query) take poll slots ahead of the 0x39
    poll: the gap between two polls grows from 750 ms to 1500 ms, still inside OPENER_FRESH_MS,
    so the opener's answer stays fresh across a toggle."""
    fresh = sp1_forced.opener_fresh_ms
    sp1_forced.start_wall_panel_search().wait(10000).opener("CLOSED")
    m = sp1_forced.mark()
    sp1_forced.wait(1000).toggle().wait(6000)
    polls = _obstruction_polls(sp1_forced, m)
    gaps = [b - a for a, b in pairwise(polls)]
    assert max(gaps) == 1500, sp1_forced.trace(m)
    assert max(gaps) < fresh


def test_opener_obstruction_counts_while_the_pin_is_clear(sp1: Door) -> None:
    """A brief or partial break the pin misses but the opener sees is still shown: its answer to
    the wall panel's 0x39 poll counts alongside the beam pin."""
    sp1.pin(False)
    m = sp1.mark()
    sp1.rx(0x39, 0x01).wait(50).pin(False)
    assert sp1.obstructions(m) == ["OBSTRUCTED"], sp1.trace(m)


def test_pin_obstruction_counts_while_the_opener_is_clear(sp1: Door) -> None:
    """The pin's break is shown although the opener's last answer was clear."""
    sp1.pin(False).rx(0x39, 0x00)
    m = sp1.mark()
    sp1.pin(True).wait(250).rx(0x39, 0x00)
    assert sp1.obstructions(m) == ["OBSTRUCTED"], sp1.trace(m)


def test_obstruction_clears_once_the_opener_clears_after_the_pin(sp1: Door) -> None:
    """The opener's answer can trail the pin by up to a poll cycle: the state stays OBSTRUCTED
    until both are clear."""
    sp1.pin(True).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.pin(False).wait(500)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.rx(0x39, 0x00)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


def test_opener_obstruction_still_counts_once_the_pin_is_detected(sp1: Door) -> None:
    """Before the pin is detected the opener's answer is shown alone; the pin's first clear
    reading does not hide an OBSTRUCTED answer that is still fresh."""
    m = sp1.mark()
    sp1.rx(0x39, 0x01)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.wait(50).pin(False)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.rx(0x39, 0x00)
    assert sp1.obstructions(m) == ["OBSTRUCTED", "CLEAR"], sp1.trace(m)


def test_repeated_opener_obstruction_is_logged_once(sp1: Door) -> None:
    """Without a detected pin, the wall panel's poll brings the same answer every 750 ms."""
    m = sp1.mark()
    for answer in (0x00, 0x00, 0x01, 0x01, 0x00):
        sp1.rx(0x39, answer).wait(750)
    assert sp1.obstructions(m) == ["CLEAR", "OBSTRUCTED", "CLEAR"], sp1.trace(m)
    assert sp1.log_texts("Obstruction state=", m) == [
        "D Obstruction state=CLEAR",
        "D Obstruction state=OBSTRUCTED",
        "D Obstruction state=CLEAR",
    ], sp1.trace(m)


def test_0x37_panel_obstruction_answer_is_a_fallback(sp1: Door) -> None:
    """Nothing shows a 0x37 panel polls 0x39 every cycle, so behind one the opener's answer is
    ignored once the beam pin is detected, as on main."""
    sp1.rx(0x37).rx(0x39, 0x01).wait(50).pin(False)
    m = sp1.mark()
    sp1.rx(0x39, 0x01).wait(50).pin(False)
    assert sp1.obstructions(m) == [], sp1.trace(m)
    assert sp1.obstruction == "CLEAR"


@pytest.mark.parametrize(
    "pulses",
    [
        pytest.param(5, id="clear_pin"),
        pytest.param(2, id="too_few_pulses"),
        pytest.param(0, id="asleep"),
    ],
)
def test_opener_obstruction_expires_without_a_new_answer(
    sp1: Door, pulses: int
) -> None:
    """A gap in the polls leaves no stale OBSTRUCTED: once the opener's answer is older than
    OPENER_FRESH_MS the pin's last clear reading is shown, whether the checks bring a pin reading or
    not (too few pulses, or the sensor asleep with the line low)."""
    fresh = sp1.opener_fresh_ms
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.obstruction_checks(fresh - 50, pulses=pulses)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.obstruction_checks(50, pulses=pulses)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


def test_opener_obstruction_expires_between_the_checks(sp1: Door) -> None:
    fresh = sp1.opener_fresh_ms
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.run(fresh)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.run(1)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


@pytest.mark.parametrize("start", [2**16 - 1000, 2**16 + 1000, 2**32 - 1000])
def test_opener_obstruction_expires_on_time_past_a_16_bit_wrap(
    sp1: Door, start: int
) -> None:
    """The opener's answer is stamped in 16 bits: it still counts for exactly OPENER_FRESH_MS
    whether the stamp is taken before, after or across a wrap of the low 16 bits of millis()."""
    fresh = sp1.opener_fresh_ms
    sp1.set_now(start).pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.obstruction_checks(fresh - 50, pulses=5)
    assert sp1.obstruction == "OBSTRUCTED", sp1.trace(m)
    sp1.obstruction_checks(50, pulses=5)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


def test_opener_obstruction_expiry_keeps_a_pin_break(sp1: Door) -> None:
    """The expiry only drops the opener's answer: a break the pin still reads stays shown."""
    fresh = sp1.opener_fresh_ms
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.pin(True).obstruction_checks(fresh, pulses=0, line_high=True)
    assert sp1.obstructions(m) == [], sp1.trace(m)
    assert sp1.obstruction == "OBSTRUCTED"


def test_each_opener_answer_renews_its_obstruction(sp1: Door) -> None:
    """An answer every 750 ms poll cycle keeps the opener's OBSTRUCTED shown well past
    OPENER_FRESH_MS, with the pin read clear every 50 ms in between."""
    fresh = sp1.opener_fresh_ms
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    for _ in range(3 * fresh // 750):
        sp1.obstruction_checks(750, pulses=5)
        sp1.rx(0x39, 0x01)
    assert sp1.obstructions(m) == [], sp1.trace(m)
    assert sp1.obstruction == "OBSTRUCTED"


# What each toggle press does to a moving or resting Security+ 1.0 door
NEXT_DOOR_STATE = {
    "OPEN": "CLOSING",
    "CLOSING": "OPENING",
    "OPENING": "STOPPED",
    "STOPPED": "CLOSING",
    "CLOSED": "OPENING",
}
# A full move: steady travel, then the soft stop's slowing steps before the limit
TRAVEL_MS = 9000 + sum(SOFT_STOP_GAPS)


class ObstructedOpener:
    """A Security+ 1.0 opener behind ratgdo's emulated wall panel, with something in the beam
    that only the opener sees: it answers each 0x39 poll OBSTRUCTED while ratgdo's beam pin
    pulses clear at each 50 ms obstruction check, the opener's answer following the check that
    sees the poll go out. Its door moves on each toggle press and reaches the limit only
    after a full move with its soft stop. answering: whether it still answers 0x39."""

    def __init__(self, sp1: Door, door: str) -> None:
        self.sp1, self.door, self.answering = sp1, door, True
        self.arrives = sp1.now + TRAVEL_MS
        self.polls: list[int] = []

    def run(self, ms: int) -> ObstructedOpener:
        for _ in range(ms // 50):
            self.tick()
        return self

    def until_poll(self) -> ObstructedOpener:
        """Run until just after a 0x39 poll is answered: a burst starts the longest gap."""
        count = len(self.polls)
        while len(self.polls) == count:
            self.tick()
        return self

    def tick(self) -> None:
        m = self.sp1.mark()
        self.sp1.obstruction_checks(50, pulses=5)
        if self.door in ("OPENING", "CLOSING") and self.sp1.now >= self.arrives:
            self.door = "OPEN" if self.door == "OPENING" else "CLOSED"
        for byte in self.sp1.sent(m):
            self.answer(byte)

    def answer(self, byte: str) -> None:
        if byte == "39":
            self.polls.append(self.sp1.now)
            if self.answering:
                self.sp1.rx(0x39, 0x01)
        elif byte == "38":
            self.sp1.rx(0x38, SECPLUS1_STATUS[self.door])
        elif byte == "3A":
            self.sp1.rx(QUERY_OTHER_STATUS, LIGHT_OFF)
        elif byte == "30":
            self.door = NEXT_DOOR_STATE[self.door]
            self.arrives = self.sp1.now + TRAVEL_MS


def _obstructed_opener(sp1: Door, door: str) -> ObstructedOpener:
    """Emulation running, the pin detected and clear, the opener answering OBSTRUCTED, the
    door confirmed at `door`; returns just after a 0x39 poll was answered."""
    sp1.start_wall_panel_search().wait(10000)
    opener = ObstructedOpener(sp1, door).run(3000)
    assert sp1.obstruction == "OBSTRUCTED"
    return opener.until_poll()


def _longest_poll_gap(opener: ObstructedOpener) -> int:
    return max(b - a for a, b in pairwise(opener.polls))


def test_opener_obstruction_held_through_a_stop_a_light_and_a_lock_press(
    sp1_forced: Door,
) -> None:
    """A Stop, a light press and a lock press take
    the emulation slots ahead of the 0x39 poll and hold it off past OPENER_FRESH_MS: the opener's
    OBSTRUCTED answer stays shown, since it does not age while the queue holds the poll."""
    opener = _obstructed_opener(sp1_forced, "OPENING")
    m = sp1_forced.mark()
    sp1_forced.stop().toggle_light().toggle_lock()
    opener.run(8000)
    assert _longest_poll_gap(opener) > sp1_forced.opener_fresh_ms, sp1_forced.trace(m)
    assert sp1_forced.obstructions(m) == [], sp1_forced.trace(m)
    assert sp1_forced.obstruction == "OBSTRUCTED"


def test_opener_obstruction_held_through_a_toggle_and_a_light_press(
    sp1_forced: Door,
) -> None:
    """A door toggle and a light press together take six slots: the 0x39 poll comes 2250 ms
    after the last, and the opener's OBSTRUCTED answer stays shown throughout."""
    opener = _obstructed_opener(sp1_forced, "CLOSED")
    m = sp1_forced.mark()
    sp1_forced.toggle().toggle_light()
    opener.run(8000)
    assert _longest_poll_gap(opener) > sp1_forced.opener_fresh_ms, sp1_forced.trace(m)
    assert sp1_forced.obstructions(m) == [], sp1_forced.trace(m)
    assert sp1_forced.obstruction == "OBSTRUCTED"


def test_opener_obstruction_expires_once_polls_go_unanswered_after_a_burst(
    sp1_forced: Door,
) -> None:
    """Holding the answer while the queue holds the poll does not keep it past the polls: once the
    burst is out, a 0x39 poll the opener no longer answers leaves it to expire within
    OPENER_FRESH_MS, and the pin's clear reading is shown."""
    opener = _obstructed_opener(sp1_forced, "CLOSED")
    opener.answering = False
    m = sp1_forced.mark()
    sp1_forced.toggle().toggle_light()
    opener.until_poll()
    first_unanswered = opener.polls[-1]
    opener.run(sp1_forced.opener_fresh_ms + 1000)
    cleared = [e.t for e in sp1_forced.since(m, "obstruction")]
    assert sp1_forced.obstructions(m) == ["CLEAR"], sp1_forced.trace(m)
    assert cleared[0] - first_unanswered < sp1_forced.opener_fresh_ms, sp1_forced.trace(
        m
    )


def test_sync_drops_the_opener_obstruction(sp1: Door) -> None:
    """A sync restarts the wall panel search, during which no 0x39 poll goes out: the opener's
    OBSTRUCTED answer is dropped at once and the clear pin is shown."""
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.start_wall_panel_search().wait(50).pin(False)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


def test_0x37_panel_drops_the_opener_obstruction(sp1: Door) -> None:
    """An OBSTRUCTED answer polled before a 0x37 panel showed up is not renewed behind it, so the
    panel's first poll drops it and the clear pin is shown at once."""
    sp1.pin(False).rx(0x39, 0x01)
    m = sp1.mark()
    sp1.rx(0x37)
    assert sp1.obstructions(m) == ["CLEAR"], sp1.trace(m)


def test_0x37_panel_keeps_the_fallback_before_the_pin_is_detected(sp1: Door) -> None:
    """Without a detected pin the opener's answer is all there is: a 0x37 panel showing up does
    not clear it."""
    sp1.rx(0x39, 0x01)
    m = sp1.mark()
    sp1.rx(0x37)
    assert sp1.obstructions(m) == [], sp1.trace(m)
    assert sp1.obstruction == "OBSTRUCTED"


# The time from one poll of the door to the next with a wall panel that also asks for light and beam
PANEL_POLL_MS = 750


@pytest.mark.parametrize("first_poll", [1, 3, 5])
def test_a_move_from_the_wall_the_opener_reports_late_is_not_manual(
    sp1_enc: Door, first_poll: int
) -> None:
    """It takes two polls that agree: the second comes up to 1.5 s after the first step."""
    d = sp1_enc.calibrated(at=0).opener("CLOSED")
    m = d.mark()
    d.steps(first_poll, +1, 150).wait(150)
    d.status(SECPLUS1_STATUS["OPENING"]).steps(PANEL_POLL_MS // 150, +1, 150).wait(140)
    assert not d.manually_operated, d.trace(m)
    d.status(SECPLUS1_STATUS["OPENING"])
    assert not d.manually_operated, d.trace(m)
    assert d.states(m) == ["OPENING"], d.trace(m)


def test_a_door_that_settles_a_step_at_the_end_stays_closed(sp1_enc: Door) -> None:
    d = sp1_enc.calibrated(at=0).opener("CLOSED")
    m = d.mark()
    d.steps(1, +1, 150).wait(12_000)
    assert d.states(m) == [], d.trace(m)
    assert not d.manually_operated, d.trace(m)


def test_a_door_reported_open_early_stays_open_past_the_learned_end(
    sp1_enc: Door,
) -> None:
    """Its last steps still move it towards the end reported: nobody pushed it."""
    d = sp1_enc.calibrated(at=0).opener("CLOSED").opener("OPENING")
    d.steps(80, +1, 100).opener("OPEN")
    m = d.mark()
    d.wait(150).steps(5, +1, 150).wait(12_000)
    assert d.states(m) == [], d.trace(m)
    assert not d.manually_operated, d.trace(m)
