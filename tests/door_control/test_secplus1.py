"""Security+ 1.0, where the door has one toggle button: Secplus1Door turns open, close and stop into
toggle sequences and follows the door status the opener reports when polled. The opener here
reports each state twice in a row, which is how a status is confirmed without a 0x37 wall panel.
Tests marked known_bug are cases main gets wrong, written as the behaviour wanted.
"""

from __future__ import annotations

import functools

import pytest

from .door import Door, known_bug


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
    sp1.open()
    # A 0x37 panel polls the opener itself, so no status query is queued after the toggle
    assert sp1.transmits(m) == ["TOGGLE_DOOR_PRESS"]
    sp1.wait(600).status(0x01)
    assert sp1.states(m) == ["OPENING"]


def test_closed_at_rest_0x51(sp1: Door) -> None:
    """Some openers report 0x51 for closed at rest (#582)."""
    sp1.status(0x51).status(0x51)
    assert sp1.state == "CLOSED"


def test_0x11_is_opening_not_closed(sp1: Door) -> None:
    """Bit 4 alone does not mean closed at rest: an open the opener reports as 0x11 for the whole
    travel shows OPENING, not CLOSED then OPEN (#730). Only 0x51 is closed at rest (#582).
    """
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.status(0x11).status(0x11).wait(10000).opener("OPEN")
    assert sp1.states(m) == ["OPENING", "OPEN"]


def test_command_bytes_are_not_a_status(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.status(0x32).status(0x32)
    assert sp1.states(m) == []


def test_open_from_closed_is_one_toggle(sp1: Door) -> None:
    sp1.opener("CLOSED")
    m = sp1.mark()
    sp1.open()
    assert sp1.transmits(m) == ["TOGGLE_DOOR_PRESS", "QUERY_DOOR_STATUS in 600"]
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
    sp1.opener("CLOSED").open().wait(600).opener("OPENING")
    m = sp1.mark()
    sp1.stop().wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 1
    assert sp1.state == "STOPPED"


def test_close_right_after_a_stop_while_closing_keeps_the_stop_sequence(
    sp1: Door,
) -> None:
    """A Close sent before the Stop's reversal is reported waits behind the STOP: the Stop's
    second toggle still goes out at OPENING, and the Close goes out once the door is at rest.
    """
    sp1.opener("OPEN").close().wait(600).opener("CLOSING")
    m = sp1.mark()
    sp1.stop().wait(300).close().wait(300).opener("OPENING")
    assert sp1.toggles(m) == 2, sp1.trace(m)
    sp1.wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 3, sp1.trace(m)


def test_stop_at_rest_drops_the_rest_of_an_open_sequence(sp1: Door) -> None:
    """A Stop while the door still reads STOPPED sends nothing, and calls off the Open's later
    toggles: none of them goes out when the door reports CLOSING."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().stop().wait(600).opener("CLOSING").wait(3000)
    assert sp1.toggles(m) == 1, sp1.trace(m)


def test_move_to_the_current_position_drops_the_rest_of_an_open_sequence(
    sp1: Door,
) -> None:
    """A move to where the door reads sends nothing, and calls off the Open's later toggles."""
    sp1.durations(20, 20).opener("STOPPED")
    m = sp1.mark()
    sp1.open().position(sp1.door_position).wait(600).opener("CLOSING").wait(3000)
    assert sp1.toggles(m) == 1, sp1.trace(m)


def test_stop_while_closing_toggles_again_once_it_reverses(sp1: Door) -> None:
    """A toggle while closing reverses the door; the second toggle stops it."""
    sp1.opener("OPEN").close().wait(600).opener("CLOSING")
    m = sp1.mark()
    sp1.stop()
    assert sp1.toggles(m) == 1
    sp1.wait(600).opener("OPENING")
    assert sp1.toggles(m) == 2
    sp1.wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2
    assert sp1.states(m) == ["OPENING", "STOPPED"]


def test_open_from_stopped_takes_three_toggles(sp1: Door) -> None:
    """From STOPPED a toggle closes; toggling at CLOSING and again at STOPPED makes it open."""
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open()
    assert sp1.toggles(m) == 1
    sp1.wait(600).opener("CLOSING")
    assert sp1.toggles(m) == 2
    sp1.wait(600).opener("STOPPED")
    assert sp1.toggles(m) == 3
    sp1.wait(600).opener("OPENING").wait(3000)
    assert sp1.toggles(m) == 3
    assert sp1.states(m) == ["CLOSING", "STOPPED", "OPENING"]


def test_sequence_follows_the_first_unconfirmed_report(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().wait(600).status(0x04)
    assert sp1.toggles(m) == 2
    assert sp1.state == "STOPPED"


def test_sequence_expires_after_two_seconds(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    sp1.open().wait(2000)
    assert sp1.logs("Door state callback expired", m)
    sp1.wait(500).opener("CLOSING").wait(3000)
    assert sp1.toggles(m) == 1
    assert sp1.state == "CLOSING"


def test_close_while_opening_stops_then_closes(sp1: Door) -> None:
    sp1.opener("CLOSED").open().wait(600).opener("OPENING")
    m = sp1.mark()
    sp1.close()
    assert sp1.toggles(m) == 1
    sp1.wait(1500).opener("STOPPED")
    assert sp1.toggles(m) == 2
    sp1.wait(600).opener("CLOSING")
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
    sp1.durations(10, 10).opener("OPEN").close().wait(600).opener("CLOSING").wait(3000)
    sp1.position(0.9)
    assert sp1.timer_pending("door_control_expiry")
    assert sp1.timer_pending("door_state_expiry")
    sp1.wait(3000)
    m = sp1.mark()
    sp1.opener("OPENING").wait(3000)
    assert sp1.toggles(m) == 0, sp1.trace(m)


def test_secplus1_cancel_keeps_door_controls_expiry(sp1: Door) -> None:
    """Secplus1's callbacks run on the first, unconfirmed status, DoorControl's only once it is confirmed.

    An unconfirmed OPENING ends Secplus1's stop sequence, which cancels its own expiry. With a shared
    timeout that also cancelled DoorControl's, so its wait for STOPPED never expired.
    """
    sp1.durations(10, 10).opener("OPEN").close().wait(600).opener("CLOSING").wait(3000)
    sp1.position(0.9).wait(600)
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
    sp1.opener("OPEN").close().wait(600).opener("CLOSING").wait(2000)
    m = sp1.mark()
    # STOP from CLOSING toggles to OPENING, then toggles again to stop; a Stop pressed at OPENING
    # is the same STOP, so it must not add a third toggle that restarts the door
    sp1.stop().wait(600).opener("OPENING").stop().wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 2, sp1.trace(m)


def test_secplus1_close_cancels_the_open_sequence(sp1: Door) -> None:
    sp1.opener("STOPPED")
    m = sp1.mark()
    # Open from STOPPED toggles at CLOSING and again at STOPPED. A Close at CLOSING sends nothing
    # (the door is already closing), so the toggle the Open still had queued for STOPPED is stale
    sp1.open().wait(600).opener("CLOSING").close()
    assert sp1.toggles(m) == 2
    sp1.wait(600).opener("STOPPED").wait(3000)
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
    are ignored (except 0x51, closed at rest)."""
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
    sp1.opener("OPEN").close().wait(600).opener("CLOSING").wait(3000)
    m = sp1.mark()
    sp1.open().wait(600).opener("OPENING").wait(3000)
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
    sp1.open().wait(600).opener("CLOSING").toggle()
    assert sp1.toggles(m) == 3, sp1.trace(m)
    sp1.wait(600).opener("STOPPED").wait(3000)
    assert sp1.toggles(m) == 3, sp1.trace(m)


# Wall panel search and emulation (Secplus1Door::start_wall_panel_search, run by sync() after boot).
# Bytes ratgdo sends as an emulated wall panel: a startup burst, then the polls repeated
EMULATION_BURST = [
    "35",
    "35",
    "35",
    "35",
    "33",
    "33",
    "53",
    "53",
    "38",
    "3A",
    "3A",
    "3A",
    "39",
    "38",
    "3A",
]
EMULATION_POLLS = ["38", "3A", "39"]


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
    """force_emulate starts emulating at once instead of after the 35 s search."""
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
    _light_polls(sp1, LIGHT_ON)
    assert sp1.since(m, "received") and "light ON" in sp1.trace(m)
    sp1.wait(60000)
    assert not sp1.emulating
    assert sp1.sent(m) == []


def test_wall_panel_startup_holds_off_emulation(sp1: Door) -> None:
    """A panel powering up sends 0x31 bytes; the search then stops without emulating."""
    m = sp1.mark()
    sp1.start_wall_panel_search().wait(9000).rx(0x31, 0x31)
    assert sp1.logs("wall panel is starting", m)
    sp1.wait(60000)
    assert not sp1.timer_pending("wall_panel_emulation")
    assert not sp1.emulating
    assert sp1.sent(m) == []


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


LIGHT_PRESS = 0x32
LIGHT_RELEASE = 0x33
# QUERY_OTHER_STATUS answers: bit 2 is the light
LIGHT_OFF = 0x00
LIGHT_ON = 0x04


def _light_polls(sp1: Door, answer: int) -> Door:
    """Two QUERY_OTHER_STATUS polls with the same answer, which confirm the light state."""
    return sp1.rx(0x3A, answer).rx(0x3A, answer)


def test_light_press_is_followed_by_two_releases(sp1: Door) -> None:
    """A single release lets some openers turn the light back about a second later; a wall panel
    keeps sending the release, so ratgdo sends it twice."""
    m = sp1.mark()
    sp1.transmitted(LIGHT_PRESS)
    assert sp1.transmits(m) == [
        "TOGGLE_LIGHT_RELEASE in 250",
        "TOGGLE_LIGHT_RELEASE in 500",
    ]


def test_light_status_settles_before_it_is_published(sp1: Door) -> None:
    """The opener's light status bounces while the light toggles. Polls within 2 s of the last
    light byte are not published; the first one after it is, without waiting for a second."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.transmitted(LIGHT_PRESS).wait(250).transmitted(LIGHT_RELEASE)
    sp1.wait(250).transmitted(LIGHT_RELEASE)
    for answer in (LIGHT_ON, LIGHT_ON, LIGHT_OFF, LIGHT_OFF, LIGHT_ON, LIGHT_ON):
        sp1.wait(300).rx(0x3A, answer)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    sp1.wait(300).rx(0x3A, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


@pytest.mark.parametrize(("second", "presses"), [("ON", 1), ("OFF", 2)])
def test_light_command_while_settling(sp1: Door, second: str, presses: int) -> None:
    """Inside the settle window the state asked for counts: a retried ON must not toggle the
    light back off, and OFF right after ON turns it back off."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").transmitted(LIGHT_PRESS).wait(300).rx(0x3A, LIGHT_ON)
    sp1.wait(700).light(second)
    assert sp1.toggles(m, "TOGGLE_LIGHT_PRESS") == presses, sp1.trace(m)


def test_light_on_then_off_before_the_press_goes_out_sends_nothing(sp1: Door) -> None:
    """Last press wins: OFF while ON's press waits cancels it, since two presses back to back read
    as one held press and leave the light on. The light stays off, so another OFF sends nothing."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").light("OFF").transmitted(LIGHT_PRESS).light("OFF")
    assert sp1.transmits(m) == ["TOGGLE_LIGHT_PRESS"], sp1.trace(m)
    assert sp1.sent(m) == [], sp1.trace(m)


def test_light_status_after_a_cancelled_press_is_not_held(sp1: Door) -> None:
    """A cancelled press goes nowhere, so the polls while it waits for its slot are not held: a
    wall button press meanwhile is published once two polls confirm it."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").light("OFF").wait(300)
    _light_polls(sp1, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


def test_light_on_off_on_before_the_press_goes_out_sends_one_press(sp1: Door) -> None:
    """A third request before the press goes out sends the press after all, with its releases."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").light("OFF").light("ON").transmitted(LIGHT_PRESS)
    assert sp1.transmits(m) == [
        "TOGGLE_LIGHT_PRESS",
        "TOGGLE_LIGHT_RELEASE in 250",
        "TOGGLE_LIGHT_RELEASE in 500",
    ], sp1.trace(m)
    assert sp1.sent(m) == ["32"], sp1.trace(m)


def test_light_off_after_the_on_press_went_out_sends_a_second_press(sp1: Door) -> None:
    """Only a press still waiting is cancelled: once ON's press is out, OFF is a press of its own."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").transmitted(LIGHT_PRESS).light("OFF").transmitted(LIGHT_PRESS)
    assert sp1.toggles(m, "TOGGLE_LIGHT_PRESS") == 1, sp1.trace(m)
    # Due after the first press's releases (LIGHT_PRESS_SPACING)
    assert sp1.toggles(m, "TOGGLE_LIGHT_PRESS in 750") == 1, sp1.trace(m)
    assert sp1.toggles(m, "TOGGLE_LIGHT_RELEASE in 250") == 2, sp1.trace(m)
    assert sp1.sent(m) == ["32", "32"], sp1.trace(m)


LIGHT_BYTES = {"TOGGLE_LIGHT_PRESS": LIGHT_PRESS, "TOGGLE_LIGHT_RELEASE": LIGHT_RELEASE}
LIGHT_ON_OFF_BYTES = [
    "TOGGLE_LIGHT_PRESS",
    "TOGGLE_LIGHT_RELEASE",
    "TOGGLE_LIGHT_RELEASE",
    "TOGGLE_LIGHT_PRESS",
    "TOGGLE_LIGHT_RELEASE",
    "TOGGLE_LIGHT_RELEASE",
]


class TransmitQueue:
    """Secplus1's pending_tx_ and loop() on the harness clock, one millisecond at a time. The
    harness only records what is queued (FakeProtocol has no queue), so this replays those records
    in the queue's own order (FirstToSend) and sends the first once due_by() says it is due and more
    than 200 ms after the last byte, through transmitted()."""

    def __init__(self, sp1: Door) -> None:
        self.sp1 = sp1
        self.queued: list[tuple[int, str]] = []
        self.read = len(sp1.events)
        self.last_sent: int | None = None
        self.sent: list[str] = []

    def _order(self, a: tuple[int, str], b: tuple[int, str]) -> int:
        return self.sp1.lib.dc_sp1_sends_after(
            a[0], b[0]
        ) - self.sp1.lib.dc_sp1_sends_after(b[0], a[0])

    def _collect(self) -> None:
        for event in self.sp1.since(self.read, "tx"):
            name, _, delay = event.text.partition(" in ")
            self.queued.append(((event.t + int(delay or 0)) % 2**32, name))
        self.read = len(self.sp1.events)
        self.queued.sort(key=functools.cmp_to_key(self._order))

    def _send_if_due(self) -> None:
        self._collect()
        now = self.sp1.now
        spaced = self.last_sent is None or (now - self.last_sent) % 2**32 > 200
        if (
            self.queued
            and spaced
            and self.sp1.lib.dc_sp1_due_by(self.queued[0][0], now)
        ):
            _, name = self.queued.pop(0)
            self.last_sent = now
            self.sp1.transmitted(LIGHT_BYTES[name])
            self.sent.append(name)

    def run_for(self, ms: int) -> TransmitQueue:
        for _ in range(ms):
            self._send_if_due()
            self.sp1.wait(1)
        return self


@pytest.mark.parametrize("off_after", [100, 300])
def test_light_off_soon_after_on_waits_for_the_on_releases(
    sp1: Door, off_after: int
) -> None:
    """The queue sends by due time: OFF's press must not go out ahead of ON's two releases, or the
    opener sees two presses back to back, or a press with the single release some openers revert."""
    _light_polls(sp1, LIGHT_OFF)
    queue = TransmitQueue(sp1)
    m = sp1.mark()
    sp1.light("ON")
    queue.run_for(off_after)
    sp1.light("OFF")
    queue.run_for(3000)
    assert queue.sent == LIGHT_ON_OFF_BYTES, sp1.trace(m)


def test_light_off_soon_after_on_across_the_millis_rollover(sp1: Door) -> None:
    """Due times compare as signed differences: OFF's press, due after millis() wraps to 0, still
    goes out after ON's releases due just before it."""
    _light_polls(sp1, LIGHT_OFF)
    sp1.wait(2**32 - 500 - sp1.now)
    queue = TransmitQueue(sp1)
    m = sp1.mark()
    sp1.light("ON")
    queue.run_for(100)
    sp1.light("OFF")
    queue.run_for(3000)
    assert queue.sent == LIGHT_ON_OFF_BYTES, sp1.trace(m)


@pytest.mark.parametrize(("before", "action"), [(LIGHT_ON, "OFF"), (LIGHT_OFF, "ON")])
def test_light_press_echo_is_not_motion(sp1: Door, before: int, action: str) -> None:
    """On ESP32 ratgdo reads back its own light press; that is not a motion event."""
    _light_polls(sp1, before)
    m = sp1.mark()
    sp1.light(action).transmitted(LIGHT_PRESS).rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == [], sp1.trace(m)


def test_light_press_from_the_panel_is_motion(sp1: Door) -> None:
    """A light press ratgdo did not send, with the light off, is motion (or the panel button)."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == ["motion DETECTED"], sp1.trace(m)


def test_panel_light_press_after_the_echo_is_motion(sp1: Door) -> None:
    """Only the echo of ratgdo's own press is dropped: a panel press read after it, while the
    light status is still settling, is motion."""
    _light_polls(sp1, LIGHT_ON)
    m = sp1.mark()
    sp1.light("OFF").transmitted(LIGHT_PRESS).rx(LIGHT_PRESS)
    sp1.wait(250).transmitted(LIGHT_RELEASE).wait(250).transmitted(LIGHT_RELEASE)
    sp1.wait(500).rx(LIGHT_PRESS)
    assert sp1.reports(m, "motion") == ["motion DETECTED"], sp1.trace(m)


def test_retried_light_on_while_the_press_waits_sends_one_toggle(sp1: Door) -> None:
    """A busy bus holds the press past the settle window: the old state polled meanwhile must not
    undo the state asked for, or a retried ON queues a second press that turns the light back off."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.light("ON").wait(2100).rx(0x3A, LIGHT_OFF).wait(300).rx(0x3A, LIGHT_OFF)
    sp1.light("ON")
    assert sp1.toggles(m, "TOGGLE_LIGHT_PRESS") == 1, sp1.trace(m)
    # The press goes out: its settle window starts then, and the opener's ON is published after it
    sp1.transmitted(LIGHT_PRESS).wait(300).rx(0x3A, LIGHT_ON)
    assert sp1.reports(m, "light") == [], sp1.trace(m)
    sp1.wait(2000).rx(0x3A, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)


def test_first_light_status_after_settling_is_published(sp1: Door) -> None:
    """A reading after the window that differs from the last held one is published at once."""
    _light_polls(sp1, LIGHT_OFF)
    m = sp1.mark()
    sp1.transmitted(LIGHT_PRESS).wait(1900).rx(0x3A, LIGHT_OFF)
    sp1.wait(200).rx(0x3A, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    # Back to two polls to confirm a change
    sp1.wait(300).rx(0x3A, LIGHT_OFF)
    assert sp1.reports(m, "light") == ["light ON"], sp1.trace(m)
    sp1.wait(300).rx(0x3A, LIGHT_OFF)
    assert sp1.reports(m, "light") == ["light ON", "light OFF"], sp1.trace(m)


def test_light_status_is_published_after_boot(sp1: Door) -> None:
    """No light byte has gone out yet, so the first polls are not held back."""
    m = sp1.mark()
    _light_polls(sp1, LIGHT_ON)
    assert sp1.reports(m, "light") == ["light ON"]


# What the opener answers each poll with: door closed, beam clear, light on
OPENER_ANSWERS = {"38": 0x05, "39": 0x00, "3A": 0x5C}


def _bus(sp1: Door, ms: int, panel: bool) -> Door:
    """Run the bus for `ms`: ratgdo hears each of its own polls with the opener's answer, as on the
    one-wire line, and a standard (889LM style) panel, when on, polls 38, 3A, 39 in between."""
    panel_polls = ["38", "3A", "39"]

    def echo() -> None:
        m = sp1.mark()
        sp1.wait(125)
        for b in sp1.sent(m):
            sp1.rx(int(b, 16), OPENER_ANSWERS.get(b, 0))

    for i in range(ms // 250):
        echo()
        if panel:
            poll = panel_polls[i % 3]
            sp1.rx(int(poll, 16), OPENER_ANSWERS[poll])
        echo()
    return sp1


@known_bug("a panel that boots after emulation started is ignored (#235, #272, #311)")
def test_wall_panel_booting_after_the_search_stops_emulation(sp1: Door) -> None:
    """Power comes back to the whole garage and the 889LM takes longer than ratgdo's 35 s search to
    boot, so ratgdo is emulating when the panel starts polling. Its polls, more than ratgdo sends,
    show a panel is there: emulation stops and stays off."""
    sp1.start_wall_panel_search().wait(36000)
    _bus(sp1, 8000, panel=False)
    assert sp1.emulating
    _bus(sp1, 5000, panel=True)
    m = sp1.mark()
    _bus(sp1, 60000, panel=True)
    assert not sp1.emulating
    assert sp1.sent(m) == [], sp1.trace(m)
