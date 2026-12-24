"""Security+ 1.0 as a whole board on a line with an opener, with and without a wall panel. What each byte
does is tested in tests/door_control; here it is the boot, the timing and that all of it is connected."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
from pathlib import Path

import pytest

from .firmware import Line, boot, build_firmware

DRIVER = Path(__file__).resolve().parent / "secplus1.cpp"

YAML = """
ratgdo:
  id: hub
  protocol: secplusv1
  output_gdo_pin: 1
  input_gdo_pin: 2
  input_obst_pin: 3
  on_sync_failed:
    - binary_sensor.template.publish:
        id: sync_failed
        state: true
binary_sensor:
  - platform: template
    id: sync_failed
    name: Sync failed
  - {platform: ratgdo, type: motion, name: Motion}
  - {platform: ratgdo, type: obstruction, name: Obstruction}
  - {platform: ratgdo, type: button, name: Button}
"""

DOOR_PRESS, DOOR_RELEASE = 0x30, 0x31
LIGHT_PRESS, LIGHT_RELEASE = 0x32, 0x33
LOCK_PRESS, LOCK_RELEASE = 0x34, 0x35
POLL_0X37, POLL_DOOR, POLL_BEAM, POLL_OTHER = 0x37, 0x38, 0x39, 0x3A
# What an emulated wall panel sends (SECPLUS1_STATES): a burst, then the last three on and on
BURST = bytes.fromhex("353535353333535338 3a3a3a39383a")
POLLS = bytes([POLL_DOOR, POLL_OTHER, POLL_BEAM])

# The opener's answers
DOOR_OPEN, DOOR_CLOSED = 0x52, 0x55
BEAM_CLEAR, BEAM_BROKEN = 0x00, 0x04
LIGHT_ON, UNLOCKED = 0x04, 0x08
OPEN, CLOSED, UNKNOWN = 1, 2, 0

SLOT_MS = 250  # between two polls
PANEL_SEARCH_MS = 35_000
SYNC_FAILS_MS = 46_000  # 45 s after the sync, which starts 1 s after boot
MINUTE_MS = 60_000


class Opener(Line):
    """An opener on the one wire all share: ratgdo reads back what it sends."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        super().__init__(firmware)
        self.answers = {
            POLL_DOOR: DOOR_CLOSED,
            POLL_BEAM: BEAM_CLEAR,
            POLL_OTHER: UNLOCKED,
        }
        self.sent: list[tuple[int, int]] = []  # when and what ratgdo sent
        firmware.set_light.argtypes = [ctypes.c_bool]
        firmware.set_lock.argtypes = [ctypes.c_bool]

    def on_the_line(self, byte: int) -> Opener:
        """A byte of anyone, and the answer when it is a poll."""
        self.put(bytes([byte, *self._answer(byte)]))
        return self

    def _answer(self, byte: int) -> list[int]:
        return [self.answers[byte]] if byte in self.answers else []

    def heard(self, data: bytes) -> None:
        for byte in data:
            self.sent.append((self.now, byte))
            self.on_the_line(byte)

    def panel(self, ms: int) -> Opener:
        """A wall panel polls for that long."""
        for slot in range(ms // SLOT_MS):
            self.on_the_line(POLLS[slot % len(POLLS)]).wait(SLOT_MS)
        return self

    @property
    def sent_bytes(self) -> bytes:
        return bytes(byte for _, byte in self.sent)


@pytest.fixture(scope="module")
def library(tmp_path_factory: pytest.TempPathFactory) -> Path:
    return build_firmware(YAML, DRIVER, tmp_path_factory.mktemp("secplus1"))


@pytest.fixture
def opener(library: Path, tmp_path: Path) -> Iterator[Opener]:
    with boot(library, tmp_path) as firmware:
        yield Opener(firmware)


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
    first, _ = opener.sent[0]
    # The search starts 1 s after boot. Its end and the first byte each wait for a check, every 2 s
    assert 1000 + PANEL_SEARCH_MS < first < 1000 + PANEL_SEARCH_MS + 2 * 2000 + 100
    assert opener.sent_bytes.startswith(BURST + POLLS + POLLS)
    gaps = {
        after - before for (before, _), (after, _) in zip(opener.sent, opener.sent[1:])
    }
    assert min(gaps) > SLOT_MS - 20
    assert max(gaps) < SLOT_MS + 20


def test_the_answers_to_its_own_polls_show(emulating: Opener) -> None:
    fw = emulating.firmware
    assert (fw.door_state(), fw.light_state(), fw.lock_state()) == (CLOSED, 0, 0)
    assert emulating.shown("Obstruction") == 0
    assert emulating.shown("Sync failed") is None
    emulating.answers = {
        POLL_DOOR: DOOR_OPEN,
        POLL_BEAM: BEAM_BROKEN,
        POLL_OTHER: LIGHT_ON,
    }
    emulating.wait(3000)
    assert (fw.door_state(), fw.light_state(), fw.lock_state()) == (OPEN, 1, 1)
    assert emulating.shown("Obstruction") == 1


def test_the_sync_fails_without_an_answer(opener: Opener) -> None:
    opener.answers = {}
    opener.wait(SYNC_FAILS_MS - 1000)
    assert opener.shown("Sync failed") is None
    opener.wait(2000)
    assert opener.shown("Sync failed") == 1


def test_a_wall_panels_polls_show_the_state(with_panel: Opener) -> None:
    fw = with_panel.firmware
    assert (fw.door_state(), fw.light_state(), fw.lock_state()) == (CLOSED, 0, 0)
    assert with_panel.shown("Obstruction") == 0


def test_ratgdo_never_polls_once_a_panel_was_seen(with_panel: Opener) -> None:
    with_panel.panel(MINUTE_MS).wait(5 * MINUTE_MS)
    assert with_panel.sent == []


def test_the_light_button_is_pressed_between_two_polls(with_panel: Opener) -> None:
    with_panel.firmware.set_light(True)
    with_panel.panel(3000)
    assert with_panel.sent_bytes == bytes([LIGHT_PRESS, LIGHT_RELEASE, LIGHT_RELEASE])


def test_the_lock_button_is_held_for_3_and_a_half_seconds(with_panel: Opener) -> None:
    with_panel.firmware.set_lock(True)
    with_panel.panel(6000)
    (pressed, press), (released, release) = with_panel.sent
    assert (press, release) == (LOCK_PRESS, LOCK_RELEASE)
    assert 3500 <= released - pressed < 3500 + SLOT_MS


def test_the_door_button_is_held_for_half_a_second(with_panel: Opener) -> None:
    with_panel.firmware.door_open()
    with_panel.panel(3000)
    # And one poll of its own, to see what the press did
    assert with_panel.sent_bytes == bytes([DOOR_PRESS, DOOR_RELEASE, POLL_DOOR])
    pressed, released, _ = (when for when, _ in with_panel.sent)
    assert 500 <= released - pressed < 500 + SLOT_MS


def test_a_press_goes_out_between_its_own_polls(emulating: Opener) -> None:
    emulating.sent.clear()
    emulating.firmware.door_open()
    emulating.wait(3000)
    buttons = [byte for byte in emulating.sent_bytes if byte not in POLLS]
    assert buttons == [DOOR_PRESS, DOOR_RELEASE]


def test_bytes_go_out_at_least_200_ms_apart(with_panel: Opener) -> None:
    with_panel.firmware.set_light(True)
    with_panel.firmware.set_lock(True)
    with_panel.firmware.door_open()
    with_panel.wait(5000)
    times = [when for when, _ in with_panel.sent]
    assert len(times) >= 7
    assert min(after - before for before, after in zip(times, times[1:])) >= 200


def test_a_press_waits_until_the_line_was_quiet(with_panel: Opener) -> None:
    with_panel.on_the_line(LIGHT_RELEASE).wait(40)
    with_panel.firmware.set_light(True)
    for _ in range(40):  # a byte every 40 ms
        with_panel.on_the_line(LIGHT_RELEASE).wait(40)
    assert with_panel.sent == []
    with_panel.wait(100)
    assert with_panel.sent_bytes == bytes([LIGHT_PRESS])


def test_the_wall_panels_door_button_shows(with_panel: Opener) -> None:
    with_panel.on_the_line(DOOR_PRESS).wait(100)
    assert with_panel.shown("Button") == 1
    with_panel.on_the_line(DOOR_RELEASE).wait(100)
    assert with_panel.shown("Button") == 0


def test_a_light_press_with_the_light_off_is_motion(with_panel: Opener) -> None:
    with_panel.on_the_line(LIGHT_PRESS).wait(100)
    assert with_panel.shown("Motion") == 1


def test_an_answer_that_comes_too_late_is_not_paired_with_its_poll(
    with_panel: Opener,
) -> None:
    for _ in range(3):
        with_panel.put(bytes([POLL_DOOR]))
        with_panel.wait(200).put(bytes([DOOR_OPEN]))
        with_panel.wait(200)
    assert with_panel.firmware.door_state() == CLOSED


def test_ratgdo_asks_for_the_door_next_to_a_0x37_panel(opener: Opener) -> None:
    for _ in range(62):
        opener.on_the_line(POLL_0X37).wait(500)
    assert opener.firmware.door_state() == CLOSED
    # Every 10 s while the door is still
    assert set(opener.sent_bytes) == {POLL_DOOR}
    assert len(opener.sent) == 3
