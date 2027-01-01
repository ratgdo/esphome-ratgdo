"""Security+ 1.0 as a whole board on a line with an opener, with and without a wall panel. What each byte
does is tested in tests/door_control; here it is the boot, the timing and that all of it is connected."""

from __future__ import annotations

import ctypes
from itertools import cycle, islice, pairwise

import pytest

from tests.door_control.door import (
    DOOR_PRESS,
    DOOR_RELEASE,
    EMULATION_BURST,
    EMULATION_POLLS,
    LIGHT_ON,
    LIGHT_PRESS,
    LIGHT_RELEASE,
    QUERY_OTHER_STATUS,
)

from .firmware import CLOSED, MINUTE_MS, OPEN, Line, secplus_yaml

YAML = (
    secplus_yaml("secplusv1")
    + """number:
  - {platform: ratgdo, type: client_id, name: Client ID}
  - {platform: ratgdo, type: rolling_code_counter, name: Rolling code}
  - {platform: ratgdo, type: closing_delay, name: Closing delay}
select:
  - {platform: ratgdo, type: log_level, name: Log level}
switch:
  - {platform: ratgdo, type: close_warning_light, name: Close warning light}
  - platform: template
    name: Old queries
    turn_on_action:
      - lambda: |-
          id(hub).query_status();
          id(hub).query_openings();
"""
)

LOCK_PRESS, LOCK_RELEASE = 0x34, 0x35
POLL_0X37, POLL_DOOR, POLL_BEAM = 0x37, 0x38, 0x39
BURST = bytes.fromhex("".join(EMULATION_BURST))
POLLS = bytes.fromhex("".join(EMULATION_POLLS))

# The opener's answers
DOOR_OPEN, DOOR_CLOSED = 0x52, 0x55
BEAM_CLEAR, BEAM_BROKEN = 0x00, 0x04
UNLOCKED = 0x08

SLOT_MS = 250  # between two polls
PANEL_SEARCH_MS = 35_000
SYNC_STARTS_MS = 1000
SYNC_TIMEOUT_MS = 45_000
SYNC_FAILS_MS = SYNC_STARTS_MS + SYNC_TIMEOUT_MS


class Opener(Line):
    """An opener on the one wire all share: ratgdo reads back what it sends."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        super().__init__(firmware)
        self.answers = {
            POLL_DOOR: DOOR_CLOSED,
            POLL_BEAM: BEAM_CLEAR,
            QUERY_OTHER_STATUS: UNLOCKED,
        }
        self.sent = bytearray()
        self.sent_at: list[int] = []

    def on_the_line(self, byte: int) -> Opener:
        """A byte of anyone, and the answer when it is a poll."""
        self.put(bytes([byte]))
        if byte in self.answers:
            self.put(bytes([self.answers[byte]]))
        return self

    def heard(self, data: bytes) -> None:
        for byte in data:
            self.sent.append(byte)
            self.sent_at.append(self.now)
            self.on_the_line(byte)

    def repeat(self, data: bytes, times: int, every_ms: int) -> Opener:
        """That many bytes, going through data again and again."""
        for byte in islice(cycle(data), times):
            self.on_the_line(byte).wait(every_ms)
        return self

    def panel(self, ms: int) -> Opener:
        """A wall panel polls for that long."""
        return self.repeat(POLLS, ms // SLOT_MS, SLOT_MS)

    @property
    def gaps(self) -> list[int]:
        """The time between each two bytes ratgdo sent."""
        return [after - before for before, after in pairwise(self.sent_at)]

    @property
    def buttons(self) -> list[int]:
        """What ratgdo sent for the buttons, without the polls."""
        return [byte for byte in self.sent if byte not in POLLS]

    @property
    def states(self) -> tuple[float | None, ...]:
        """Door, light, lock and obstruction."""
        names = ("Light", "Lock", "Obstruction")
        return self.firmware.door_state(), *(self.shown(name) for name in names)


@pytest.fixture
def opener(firmware: ctypes.CDLL) -> Opener:
    return Opener(firmware)


@pytest.fixture
def with_panel(opener: Opener) -> Opener:
    """A wall panel polled since boot."""
    return opener.panel(5000)


@pytest.fixture
def emulating(opener: Opener) -> Opener:
    """No wall panel, so ratgdo polls."""
    return opener.wait(MINUTE_MS)


def test_ratgdo_listens_first_then_acts_as_the_wall_panel(opener: Opener) -> None:
    opener.wait(PANEL_SEARCH_MS + MINUTE_MS)
    searched = SYNC_STARTS_MS + PANEL_SEARCH_MS
    # The end of the search and the first byte each wait for a check, every 2 s
    assert searched < opener.sent_at[0] < searched + 2 * 2000 + 100
    assert opener.sent.startswith(BURST + POLLS + POLLS)
    assert min(opener.gaps) > SLOT_MS - 20
    assert max(opener.gaps) < SLOT_MS + 20


def test_the_answers_to_its_own_polls_show(emulating: Opener) -> None:
    assert emulating.states == (CLOSED, 0, 0, 0)
    assert emulating.shown("Sync failed") is None
    emulating.answers = {
        POLL_DOOR: DOOR_OPEN,
        POLL_BEAM: BEAM_BROKEN,
        QUERY_OTHER_STATUS: LIGHT_ON,
    }
    emulating.wait(3000)
    assert emulating.states == (OPEN, 1, 1, 1)


def test_the_sync_fails_without_an_answer(opener: Opener) -> None:
    opener.answers = {}
    opener.wait(SYNC_FAILS_MS - 1000)
    assert opener.shown("Sync failed") is None
    opener.wait(2000)
    assert opener.shown("Sync failed") == 1


def test_only_the_first_failed_sync_runs_the_actions(opener: Opener) -> None:
    opener.answers = {}
    opener.wait(SYNC_FAILS_MS + 1000)
    opener.firmware.clear_sync_failed()
    opener.command("Sync").wait(SYNC_FAILS_MS + 1000)
    assert opener.shown("Sync failed") == 0


def test_a_second_sync_starts_the_wait_again(opener: Opener) -> None:
    opener.answers = {}
    opener.wait(40_000).command("Sync").wait(SYNC_TIMEOUT_MS - 1000)
    assert opener.shown("Sync failed") is None  # the first wait has ended by now
    opener.wait(2000)
    assert opener.shown("Sync failed") == 1


def test_a_wall_panels_polls_show_the_state(with_panel: Opener) -> None:
    assert with_panel.states == (CLOSED, 0, 0, 0)


def test_ratgdo_never_polls_once_a_panel_was_seen(with_panel: Opener) -> None:
    with_panel.panel(MINUTE_MS).wait(5 * MINUTE_MS)
    assert with_panel.sent == b""


def test_the_light_button_is_pressed_between_two_polls(with_panel: Opener) -> None:
    with_panel.command("Light").panel(3000)
    assert with_panel.sent == bytes([LIGHT_PRESS, LIGHT_RELEASE, LIGHT_RELEASE])


@pytest.mark.parametrize(
    ("name", "sent", "held_ms"),
    [
        ("Lock", [LOCK_PRESS, LOCK_RELEASE], 3500),
        # And one poll of its own, to see what the press did
        ("Toggle", [DOOR_PRESS, DOOR_RELEASE, POLL_DOOR], 500),
    ],
)
def test_the_lock_and_door_buttons_are_held(
    with_panel: Opener, name: str, sent: list[int], held_ms: int
) -> None:
    with_panel.command(name).panel(held_ms + 2500)
    assert with_panel.sent == bytes(sent)
    assert held_ms <= with_panel.gaps[0] < held_ms + SLOT_MS


def test_a_press_goes_out_between_its_own_polls(emulating: Opener) -> None:
    emulating.sent.clear()
    emulating.command("Toggle").wait(3000)
    assert emulating.buttons == [DOOR_PRESS, DOOR_RELEASE]


@pytest.mark.parametrize(
    ("door", "buttons"),
    [
        pytest.param(DOOR_OPEN, [], id="would-close-it"),
        pytest.param(DOOR_CLOSED, [DOOR_PRESS, DOOR_RELEASE], id="opens-it"),
    ],
)
def test_no_press_closes_the_door_with_the_beam_blocked(
    opener: Opener, door: int, buttons: list[int]
) -> None:
    opener.answers |= {POLL_DOOR: door, POLL_BEAM: BEAM_BROKEN}
    opener.panel(5000).command("Toggle").panel(3000)
    assert opener.buttons == buttons


def test_bytes_go_out_at_least_200_ms_apart(with_panel: Opener) -> None:
    with_panel.command("Light").command("Lock").command("Toggle").wait(5000)
    assert len(with_panel.sent) >= 7
    assert min(with_panel.gaps) >= 200


def test_a_press_waits_until_the_line_was_quiet(with_panel: Opener) -> None:
    with_panel.on_the_line(LIGHT_RELEASE).wait(40)
    with_panel.command("Light").repeat(bytes([LIGHT_RELEASE]), 40, every_ms=40)
    assert with_panel.sent == b""
    with_panel.wait(100)
    assert with_panel.sent == bytes([LIGHT_PRESS])


def test_the_wall_panels_door_button_shows(with_panel: Opener) -> None:
    with_panel.on_the_line(DOOR_PRESS).wait(100)
    assert with_panel.shown("Button") == 1
    with_panel.on_the_line(DOOR_RELEASE).wait(100)
    assert with_panel.shown("Button") == 0


def test_a_light_press_with_the_light_off_is_motion(with_panel: Opener) -> None:
    with_panel.on_the_line(LIGHT_PRESS).wait(100)
    assert with_panel.shown("Motion") == 1


def test_ratgdo_asks_for_the_door_next_to_a_0x37_panel(opener: Opener) -> None:
    opener.repeat(bytes([POLL_0X37]), 62, every_ms=500)
    assert opener.firmware.door_state() == CLOSED
    # Every 10 s while the door is still
    assert opener.sent == bytes([POLL_DOOR] * 3)


@pytest.mark.parametrize(
    ("name", "value"), [("Client ID", 0x7FF539), ("Rolling code", 100)]
)
def test_a_number_of_security_plus_2_is_kept_and_sends_nothing(
    with_panel: Opener, name: str, value: int
) -> None:
    with_panel.command(name, value).panel(5000)
    assert with_panel.shown(name) == value
    assert not with_panel.sent


def test_the_queries_in_a_users_lambda_send_nothing(with_panel: Opener) -> None:
    """#384: configs call them on any protocol, so they have to stay."""
    with_panel.command("Old queries").panel(3000)
    assert with_panel.sent == b""


@pytest.mark.parametrize(
    ("level", "logged"), [(0, False), (1, True)], ids=["normal", "verbose"]
)
def test_the_packets_are_logged_at_the_verbose_level(
    with_panel: Opener, capfd: pytest.CaptureFixture[str], level: int, logged: bool
) -> None:
    with_panel.command("Log level", level).panel(2000)
    assert ("Received packet: [38:55]" in capfd.readouterr().out) == logged


def test_the_line_is_released_for_a_restart(emulating: Opener) -> None:
    assert not emulating.firmware.fw_line_released()
    emulating.firmware.fw_shut_down()
    assert emulating.firmware.fw_line_released()


def test_the_light_flashes_until_the_door_closes(opener: Opener) -> None:
    """Each change is a press of the light button, complete before the next one and before the door's."""
    opener.answers[POLL_DOOR] = DOOR_OPEN
    opener.panel(5000).command("Closing delay", 5).command("Close warning light")
    opener.command("Toggle").panel(7000)
    press = [LIGHT_PRESS, LIGHT_RELEASE, LIGHT_RELEASE]
    assert opener.buttons == press * 4 + [DOOR_PRESS, DOOR_RELEASE]
    assert opener.shown("Light") == 0
