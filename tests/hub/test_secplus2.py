"""Security+ 2.0 as a whole board: the opener's packets to the entities, the sync after boot, and the
client ID and rolling code of what ratgdo sends."""

from __future__ import annotations

from collections import defaultdict
import ctypes
from itertools import accumulate
from pathlib import Path
from typing import NamedTuple

import pytest

from components.ratgdo.select import TTC_LIMIT_MINUTES
from tests.door_control.door import (
    BATTERY_STATUS,
    CLEAR_PAIRED_DEVICES,
    DOOR_ACTION,
    GET_OPENINGS,
    GET_PAIRED_DEVICES,
    GET_STATUS,
    LEARN,
    LIGHT,
    LOCK,
    MOTION,
    MOTOR_ON,
    OBST_1,
    TTC_ACTION,
    TTC_CLOSING_ALERT,
    TTC_COUNTDOWN,
    TTC_DISABLED,
    TTC_ENABLED_COUNTING,
    TTC_ENABLED_HOLDING,
    TTC_ENABLED_READY,
    TTC_GET_LIMIT,
    TTC_GET_STATE,
    TTC_LIMIT,
    TTC_SET_LIMIT,
    TTC_STATE,
    TTC_UNDECODED,
    known_bug,
    seconds_bytes,
)

from .firmware import (
    CLOSED,
    CLOSING,
    LINE_PIN,
    MINUTE_MS,
    OBST_PIN,
    OPEN,
    OPENING,
    SAVED_MS,
    STOPPED,
    UNKNOWN,
    Board,
    Line,
    boot,
    replace_saved,
    secplus_yaml,
)

YAML = (
    secplus_yaml("secplusv2")
    + """  - {platform: ratgdo, type: motor, name: Motor}
  - {platform: ratgdo, type: light_button, name: Light button}
  - {platform: ratgdo, type: close_refused, name: Close refused}
sensor:
  - {platform: ratgdo, type: openings, id: openings, name: Openings}
  - {platform: ratgdo, type: paired_devices_total, name: Paired}
  - {platform: ratgdo, type: paired_devices_remotes, name: Remotes}
  - {platform: ratgdo, type: paired_devices_keypads, name: Keypads}
  - {platform: ratgdo, type: paired_devices_wall_controls, name: Wall controls}
  - {platform: ratgdo, type: paired_devices_accessories, name: Accessories}
  - {platform: ratgdo, type: ttc_limit, name: Auto close limit}
number:
  - {platform: ratgdo, type: client_id, name: Client ID}
  - {platform: ratgdo, type: rolling_code_counter, name: Rolling code}
switch:
  - {platform: ratgdo, type: learn, name: Learn}
  - {platform: ratgdo, type: hold_auto_close, name: Hold}
select:
  - {platform: ratgdo, type: ttc_limit, name: Auto close time}
  - {platform: ratgdo, type: log_level, name: Log level}
cover:
  - {platform: ratgdo, name: Door}
text_sensor:
  - {platform: ratgdo, type: ttc_state, name: Auto close}
  - {platform: ratgdo, type: battery_state, name: Battery}
packages:
  secplusv2_button:  # secplus_yaml() has a button: list already
    button:
      - {platform: ratgdo, type: query_openings, name: Ask for the openings}
      - {platform: ratgdo, type: close_with_warning, name: Close with warning}
"""
)

PACKET_LENGTH = 19
OPENER_ID = 0x12345678
SYNC_MS = 5000
# The waits between the sync's tries while something stays unknown; it fails at the end of the last one
SYNC_WAITS_MS = [wait for wait in (750, 1125, 1687, 2530, 3795) for _ in range(3)] + [
    5692
]
SYNC_TRIES_MS = list(accumulate(SYNC_WAITS_MS, initial=0))
SYNC_FAILS_MS = SYNC_TRIES_MS[-1]
SYNC_LATE_MS = 50  # at most, each try being up to one loop late


CODES_AHEAD_ACCEPTED = 8  # by the opener in #1301, for door commands; 13 was ignored


class Packet(NamedTuple):
    command: int
    nibble: int = 0
    byte1: int = 0
    byte2: int = 0


# The packets only the opener sends that door.py does not have
STATUS = 0x081
OBST_2 = 0x085
PAIRED = 0x308
OPENINGS = 0x48C

FULL = 8  # the battery
TTC_HOLD_TOGGLE = 4  # byte1 of a TTC_ACTION
FIVE_MINUTES, TEN_MINUTES = seconds_bytes(300), seconds_bytes(600)
FIVE_MINUTES_OPTION = TTC_LIMIT_MINUTES.index(5)
TEN_MINUTES_OPTION = TTC_LIMIT_MINUTES.index(10)
BEAM_CLEAR = 0x40  # byte1 of a STATUS
LIGHT_ON, LOCKED, LEARNING = 0b10, 0b1, 0b100000  # byte2 of a STATUS
CLOSED_STATUS = Packet(STATUS, CLOSED, BEAM_CLEAR, 0)

ANSWERS = {
    Packet(GET_STATUS): CLOSED_STATUS,
    Packet(GET_OPENINGS): Packet(OPENINGS, 0, 0x01, 0x02),
    **{
        Packet(GET_PAIRED_DEVICES, kind): Packet(PAIRED, kind, 0, 5 - kind)
        for kind in range(5)
    },
    Packet(TTC_GET_STATE, 1): Packet(TTC_STATE, 0, TTC_ENABLED_READY),
    Packet(TTC_GET_LIMIT, 1): Packet(TTC_LIMIT, 0, *TEN_MINUTES),
}

# The limit is asked for once the auto close state is known
SYNC_QUERIES = set(ANSWERS) - {Packet(TTC_GET_LIMIT, 1)}


class Opener(Line):
    """The opener. It answers what answers has."""

    def __init__(self, firmware: ctypes.CDLL, answers: dict[Packet, Packet]) -> None:
        super().__init__(firmware)
        self.answers = dict(answers)
        self.light_code: int | None = None  # of the last LIGHT seen
        self.follows_light = True
        self.received: list[Packet] = []
        self.received_ms: list[int] = []
        self.rolling_codes: list[int] = []
        self.client_ids: list[int] = []
        firmware.encode_wireline.restype = ctypes.c_int8
        firmware.decode_wireline.restype = ctypes.c_int8
        firmware.encode_wireline.argtypes = [
            ctypes.c_uint32,
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.c_char_p,
        ]

    def wire(self, packet: Packet, sender: int = OPENER_ID) -> bytes:
        fixed = (packet.command & ~0xFF) << 24 | sender
        data = (
            packet.byte2 << 24
            | packet.byte1 << 16
            | packet.nibble << 8
            | (packet.command & 0xFF)
        )
        wire = ctypes.create_string_buffer(PACKET_LENGTH)
        assert self.firmware.encode_wireline(1, fixed, data, wire) == 0
        return wire.raw

    def send_bytes(self, data: bytes) -> Opener:
        self.put(data)
        return self.wait(100)

    def line_busy(self, busy: bool = True) -> Opener:
        """Another device sends."""
        self.firmware.fw_set_pin(LINE_PIN, busy)
        return self

    def send(self, *packet: int, sender: int = OPENER_ID) -> Opener:
        return self.send_bytes(self.wire(Packet(*packet), sender))

    def _take(self, wire: bytes) -> None:
        rolling, fixed, data = ctypes.c_uint32(), ctypes.c_uint64(), ctypes.c_uint32()
        error = self.firmware.decode_wireline(
            wire, ctypes.byref(rolling), ctypes.byref(fixed), ctypes.byref(data)
        )
        assert error == 0
        packet = Packet(
            (fixed.value >> 24) & 0xF00 | data.value & 0xFF,
            (data.value >> 8) & 0xF,
            (data.value >> 16) & 0xFF,
            data.value >> 24,
        )
        self.received.append(packet)
        self.received_ms.append(self.now)
        self.rolling_codes.append(rolling.value)
        self.client_ids.append(fixed.value & 0xFFFFFFFF)
        if packet.command == LIGHT:
            self._light(packet.nibble, rolling.value)
        if packet in self.answers:
            self.put(self.wire(self.answers[packet]))

    def _light(self, on: int, code: int) -> None:
        """A code already seen is ignored; one too far ahead is too, but the next one is taken."""
        last = code - 1 if self.light_code is None else self.light_code
        self.light_code = max(last, code)
        if (
            self.follows_light
            and last < code <= last + CODES_AHEAD_ACCEPTED
            and Packet(GET_STATUS) in self.answers
        ):
            status = self.answers[Packet(GET_STATUS)]
            self.answers[Packet(GET_STATUS)] = status._replace(
                byte2=status.byte2 & ~LIGHT_ON | LIGHT_ON * on
            )

    @property
    def commands(self) -> set[int]:
        return {packet.command for packet in self.received}

    def heard(self, data: bytes) -> None:
        for start in range(0, len(data), PACKET_LENGTH):
            self._take(data[start : start + PACKET_LENGTH])


@pytest.fixture
def opener(firmware: ctypes.CDLL) -> Opener:
    """An opener that answered everything asked after boot."""
    return Opener(firmware, ANSWERS).wait(SYNC_MS)


@pytest.fixture
def silent(firmware: ctypes.CDLL) -> Opener:
    """An opener that answers nothing."""
    return Opener(firmware, {})


@pytest.fixture
def mute(opener: Opener) -> Opener:
    """An opener that no longer tells its door state, the only value ratgdo misses. A sync then asks for
    the status alone, so each packet goes out right at its try."""
    opener.answers = {}
    opener.send(STATUS, 6, BEAM_CLEAR)  # no such state: unknown
    opener.received_ms.clear()
    opener.received.clear()
    return opener


def test_the_sync_fills_every_value(opener: Opener) -> None:
    assert opener.firmware.door_state() == CLOSED
    assert opener.shown("Openings") == 0x0102
    assert TTC_GET_STATE in opener.commands
    names = ("Paired", "Remotes", "Keypads", "Wall controls", "Accessories")
    assert [opener.shown(name) for name in names] == [5, 4, 3, 2, 1]


def test_only_the_last_of_several_changes_goes_out(opener: Opener) -> None:
    opener.firmware.set_openings(5)
    opener.firmware.set_openings(6)
    # From the main loop, not from within the change
    assert opener.shown("Openings") == 0x0102
    published = opener.firmware.openings_published()
    opener.wait(100)
    assert opener.shown("Openings") == 6
    assert opener.firmware.openings_published() == published + 1


def test_nothing_more_is_asked_once_synced(opener: Opener) -> None:
    opener.received.clear()
    opener.wait(SYNC_FAILS_MS)
    assert not set(opener.received) & set(ANSWERS)
    assert opener.shown("Sync failed") is None


def test_the_sync_fails_without_an_answer(silent: Opener) -> None:
    silent.wait(30_000)
    assert silent.shown("Sync failed") is None
    assert set(silent.received) >= SYNC_QUERIES
    silent.wait(15_000)
    assert silent.shown("Sync failed") == 1


def sync_tries(start: int) -> list[int]:
    """When a sync begun at start asks."""
    return [start + ms for ms in SYNC_TRIES_MS]


def test_the_sync_waits_longer_after_every_third_try(mute: Opener) -> None:
    start = mute.now
    mute.command("Sync").wait(2 * SYNC_FAILS_MS)
    assert set(mute.received) == {Packet(GET_STATUS)}
    assert mute.received_ms == pytest.approx(sync_tries(start), abs=SYNC_LATE_MS)


def test_a_busy_line_does_not_shift_the_sync(mute: Opener) -> None:
    start = mute.now
    mute.line_busy().command("Sync").wait(5000)
    assert not mute.received
    mute.line_busy(False).wait(2 * SYNC_FAILS_MS)
    # Those before 5 s went out as one, once the line was free
    late = [start + 5000, *(ms for ms in sync_tries(start) if ms > start + 5000)]
    assert mute.received_ms == pytest.approx(late, abs=SYNC_LATE_MS)


def test_the_sync_fails_at_its_last_try(mute: Opener) -> None:
    mute.command("Sync").wait(SYNC_FAILS_MS - SYNC_LATE_MS)
    assert mute.shown("Sync failed") is None
    assert mute.wait(2 * SYNC_LATE_MS).shown("Sync failed") == 1


def test_a_sync_during_another_starts_the_waits_over(mute: Opener) -> None:
    mute.command("Sync").wait(20_000)
    mute.received_ms.clear()
    start = mute.now
    mute.command("Sync").wait(SYNC_FAILS_MS - SYNC_LATE_MS)
    assert mute.received_ms == pytest.approx(sync_tries(start)[:-1], abs=SYNC_LATE_MS)


@pytest.mark.parametrize(
    ("packet", "name", "value"),
    [
        ((MOTION,), "Motion", 1),
        ((MOTOR_ON,), "Motor", 1),
        ((DOOR_ACTION, 0, 1), "Button", 1),
        ((DOOR_ACTION, 0, 3), "Button", 1),  # only the lowest bit is the button
        ((OBST_1, 0, 0, 0x09), "Obstruction", 1),
        ((OPENINGS, 0, 0x12, 0x34), "Openings", 0x1234),
        ((PAIRED, 0, 0, 9), "Paired", 9),
        ((PAIRED, 1, 0, 9), "Remotes", 9),
        ((PAIRED, 2, 0, 9), "Keypads", 9),
        ((PAIRED, 3, 0, 9), "Wall controls", 9),
        ((PAIRED, 4, 0, 9), "Accessories", 9),
        ((TTC_LIMIT, 0, *FIVE_MINUTES), "Auto close limit", 300),
    ],
)
def test_a_packet_reaches_its_entity(
    opener: Opener, packet: tuple[int, ...], name: str, value: float
) -> None:
    assert opener.shown(name) != value
    opener.send(*packet)
    assert opener.shown(name) == value


def test_a_status_holds_door_light_lock_and_learn(opener: Opener) -> None:
    names = ("Light", "Lock", "Learn")
    assert [opener.shown(name) for name in names] == [0, 0, 0]
    opener.send(STATUS, OPENING, 0, LIGHT_ON | LOCKED | LEARNING)
    assert opener.firmware.door_state() == OPENING
    assert [opener.shown(name) for name in names] == [1, 1, 1]


@known_bug("The STATUS bit shows an obstruction while the beam sensor sleeps")
def test_a_status_does_not_show_an_obstruction_while_the_beam_sensor_sleeps(
    opener: Opener,
) -> None:
    """The beam pin is low from boot on: the sensor sleeps."""
    opener.send(STATUS, CLOSED, 0)
    assert opener.shown("Obstruction") == 0


def test_a_beam_sensor_that_wakes_reads_blocked_only_after_700_ms(
    opener: Opener,
) -> None:
    """A sleeping sensor holds the line low. Awake it pulses, but not at once: until then the high line
    of a blocked beam is not believed."""
    set_pin = opener.firmware.fw_set_pin
    set_pin(OBST_PIN, 0)
    opener.wait(1000)
    set_pin(OBST_PIN, 1)
    assert opener.wait(550).shown("Obstruction") == 0
    assert opener.wait(300).shown("Obstruction") == 1


def test_an_unknown_door_state_shows_as_unknown(opener: Opener) -> None:
    opener.send(STATUS, 6, BEAM_CLEAR)  # the states end at 5
    assert opener.firmware.door_state() == UNKNOWN


def test_openings_not_asked_for_count_only_once_the_number_is_known(
    silent: Opener,
) -> None:
    silent.wait(SYNC_MS).send(OPENINGS, 1, 0, 7)
    assert silent.shown("Openings") != 7
    silent.send(OPENINGS, 0, 0, 7).send(OPENINGS, 1, 0, 8)
    assert silent.shown("Openings") == 8


@pytest.mark.parametrize(
    ("before", "action", "light"),
    [(LIGHT_ON, 0, 0), (0, 1, 1), (LIGHT_ON, 2, 0), (0, 2, 1)],
)
def test_a_light_command_of_a_wall_control_shows_at_once(
    opener: Opener, before: int, action: int, light: int
) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, before).send(LIGHT, action)
    assert opener.shown("Light") == light


def test_a_light_the_opener_turns_off_runs_on_turn_off(opener: Opener) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON).wait(500)
    assert opener.shown("Light went off") == 0
    opener.send(STATUS, CLOSED, BEAM_CLEAR).wait(500)
    assert opener.shown("Light went off") == 1


def test_a_light_the_opener_turns_on_runs_on_turn_on(opener: Opener) -> None:
    opener.command("Light", 0).wait(1500)
    assert opener.shown("Light went off") == 1
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON).wait(500)
    assert opener.shown("Light went off") == 0


def test_a_light_command_wins_over_a_report_not_shown_yet(opener: Opener) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON).wait(500)
    opener.received.clear()
    opener.put(opener.wire(Packet(STATUS, CLOSED, BEAM_CLEAR), OPENER_ID))
    # The packet takes 20 ms; the hub has read it, and the light shows it in the next loop
    opener.wait(21).command("Light").wait(1500)
    assert light_commands(opener) == [1]
    assert opener.shown("Light") == 1


def test_an_unknown_light_command_of_a_wall_control_changes_nothing(
    opener: Opener,
) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON).send(LIGHT, 5)
    assert opener.shown("Light") == 1


def test_a_light_button_press_does_not_tell_whether_the_light_is_on(
    silent: Opener,
) -> None:
    """The press toggles a light whose state ratgdo does not know, so a light command after it is
    still not sent."""
    silent.wait(SYNC_MS).send(LIGHT, 2).command("Light").wait(1000)
    assert LIGHT not in silent.commands


def test_a_count_of_an_unknown_kind_of_device_changes_nothing(opener: Opener) -> None:
    opener.send(PAIRED, 5, 0, 9)
    names = ("Paired", "Remotes", "Keypads", "Wall controls", "Accessories")
    assert [opener.shown(name) for name in names] == [5, 4, 3, 2, 1]


def test_the_button_is_released_again(opener: Opener) -> None:
    opener.send(DOOR_ACTION, 0, 1).send(DOOR_ACTION, 0, 0)
    assert opener.shown("Button") == 0


def test_a_refused_close_shows_until_the_door_has_closed(opener: Opener) -> None:
    """As a LiftMaster 8550 sends it: a press with the beam blocked, then a close that works."""
    opener.send(STATUS, OPEN, BEAM_CLEAR)
    opener.send(OBST_1, 0, 0, 0x08).send(OBST_2)
    assert opener.shown("Close refused") == 0
    opener.send(OBST_1).send(OBST_2, 0, 0, 0x20)
    assert opener.shown("Close refused") == 1
    opener.send(STATUS, CLOSING, BEAM_CLEAR)
    assert opener.shown("Close refused") == 1
    opener.send(OBST_1).send(OBST_2)
    assert opener.shown("Close refused") == 0


def test_a_closed_door_ends_a_refused_close_by_itself(opener: Opener) -> None:
    """The opener sends the OBST_2 that ends it once, so it can be lost."""
    opener.send(STATUS, OPEN, BEAM_CLEAR).send(OBST_2, 0, 0, 0x20)
    assert opener.shown("Close refused") == 1
    opener.send(STATUS, CLOSED, BEAM_CLEAR)
    assert opener.shown("Close refused") == 0


def test_a_light_button_press_shows_for_a_moment(opener: Opener) -> None:
    assert opener.shown("Light button") == 0
    opener.send(LIGHT, 2)
    assert opener.shown("Light button") == 1
    opener.wait(200)
    assert opener.shown("Light button") == 0


def test_a_second_light_button_press_shows_again(opener: Opener) -> None:
    opener.send(LIGHT, 2).wait(300).send(LIGHT, 2)
    assert opener.shown("Light button") == 1


@pytest.mark.parametrize(
    "packet",
    [
        pytest.param((MOTION,), id="motion"),
        pytest.param((DOOR_ACTION, 0, 1), id="door button"),
        pytest.param((LIGHT, 1), id="light on"),
        pytest.param((STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON), id="light came on"),
    ],
)
def test_only_the_light_button_shows_as_one(
    opener: Opener, packet: tuple[int, ...]
) -> None:
    opener.send(*packet)
    assert opener.shown("Light button") == 0


def test_ratgdos_own_light_command_is_no_button_press(opener: Opener) -> None:
    opener.command("Light", 1).wait(300)
    assert opener.received[-1].command == LIGHT
    opener.send(LIGHT, 2, sender=opener.client_ids[-1])
    assert opener.shown("Light button") == 0


def test_motion_clears_after_3_seconds(opener: Opener) -> None:
    opener.send(MOTION).wait(2500)
    assert opener.shown("Motion") == 1
    opener.wait(600)
    assert opener.shown("Motion") == 0


def test_motion_with_the_light_off_asks_whether_it_came_on(opener: Opener) -> None:
    opener.received.clear()
    opener.send(MOTION).wait(1000)
    assert Packet(GET_STATUS) in opener.received


def test_motion_with_the_light_on_asks_for_nothing(opener: Opener) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON).received.clear()
    opener.send(MOTION).wait(1000)
    assert Packet(GET_STATUS) not in opener.received


def test_motion_after_ratgdos_own_light_on_asks_for_nothing(opener: Opener) -> None:
    """The light counts as on from the command, before the opener reports it."""
    opener.command("Light", 1).wait(1500).received.clear()
    opener.send(MOTION).wait(1000)
    assert Packet(GET_STATUS) not in opener.received


def test_the_motor_starting_with_the_door_still_asks_for_the_status(
    opener: Opener,
) -> None:
    opener.received.clear()
    opener.send(MOTOR_ON).wait(SYNC_MS)
    assert Packet(GET_STATUS) in opener.received


def test_the_end_of_learning_asks_for_the_paired_devices(opener: Opener) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LEARNING).received.clear()
    opener.send(*CLOSED_STATUS).wait(SYNC_MS)
    kinds = {p.nibble for p in opener.received if p.command == GET_PAIRED_DEVICES}
    assert kinds == {0, 1, 2, 3, 4}


@pytest.mark.parametrize(
    ("kind", "cleared"),
    [
        ("all", [0, 1, 2, 3]),
        ("remote", [0]),
        ("keypad", [1]),
        ("wall", [2]),
        ("accessory", [3]),
    ],
)
def test_the_wipe_action_clears_the_kind_named(
    opener: Opener, kind: str, cleared: list[int]
) -> None:
    """As the wipe_devices_from_gdo_memory action of the board YAMLs calls it."""
    opener.received.clear()
    opener.firmware.clear_paired_devices(kind.encode())
    opener.wait(SYNC_MS)
    sent = [p.nibble for p in opener.received if p.command == CLEAR_PAIRED_DEVICES]
    assert sent == cleared


# None, words as long as a real kind, and real kinds in the plural
@pytest.mark.parametrize(
    "kind",
    ["", "xyz", "window", "cars", "something", "remotes", "keypads", "accessories"],
)
def test_the_wipe_action_clears_nothing_for_an_unknown_kind(
    opener: Opener, kind: str
) -> None:
    opener.received.clear()
    opener.firmware.clear_paired_devices(kind.encode())
    assert not opener.wait(SYNC_MS).received


def test_the_auto_close_state_and_countdown_show(opener: Opener) -> None:
    opener.send(TTC_STATE, 0, TTC_ENABLED_COUNTING).send(TTC_COUNTDOWN, 0, 0x01, 0x04)
    assert opener.text("Auto close") == "Counting"
    assert opener.firmware.ttc_countdown() == 0x0104


def test_an_unknown_auto_close_state_changes_nothing(opener: Opener) -> None:
    opener.send(TTC_STATE, 0, TTC_ENABLED_HOLDING).send(TTC_STATE, 0, TTC_UNDECODED)
    assert opener.text("Auto close") == "Holding"


def test_a_limit_refused_before_the_first_report_leaves_it_unknown(
    silent: Opener,
) -> None:
    silent.wait(1000).command("Auto close time", FIVE_MINUTES_OPTION).wait(200)
    assert silent.shown("Auto close limit") is None


def test_a_packet_with_ratgdos_own_id_is_ignored(opener: Opener) -> None:
    opener.send(STATUS, OPEN, BEAM_CLEAR, sender=opener.client_ids[0])
    assert opener.firmware.door_state() == CLOSED


def test_a_broken_packet_is_dropped_and_the_next_one_read(opener: Opener) -> None:
    wire = opener.wire(Packet(STATUS, OPEN, BEAM_CLEAR))
    # One bit wrong: still a STATUS with an open door, but the parity does not fit
    opener.send_bytes(wire[:8] + bytes([wire[8] ^ 1]) + wire[9:])
    assert opener.firmware.door_state() == CLOSED
    opener.send_bytes(wire)
    assert opener.firmware.door_state() == OPEN


def test_a_packet_of_an_unknown_type_changes_nothing(opener: Opener) -> None:
    opener.send(0x3FF, 1, 2, 3).send(MOTION)
    assert opener.firmware.door_state() == CLOSED
    assert opener.shown("Motion") == 1


def test_the_status_is_asked_for_after_6_minutes_without_one(opener: Opener) -> None:
    opener.received.clear()
    opener.wait(5 * MINUTE_MS)
    assert Packet(GET_STATUS) not in opener.received
    opener.wait(3 * MINUTE_MS)
    assert Packet(GET_STATUS) in opener.received


def test_the_status_is_asked_for_again_only_6_minutes_later(opener: Opener) -> None:
    opener.received.clear()
    opener.answers = {}
    opener.wait(10 * MINUTE_MS)
    assert opener.received.count(Packet(GET_STATUS)) == 1


def test_the_status_is_not_asked_for_while_reports_come(opener: Opener) -> None:
    opener.received.clear()
    for _ in range(4):
        opener.wait(4 * MINUTE_MS).send(*CLOSED_STATUS)
    assert Packet(GET_STATUS) not in opener.received


def test_a_battery_report_shows(opener: Opener) -> None:
    opener.send(BATTERY_STATUS, 0, FULL)
    assert opener.text("Battery") == "Full"


def test_an_unknown_battery_report_replaces_the_last_one(opener: Opener) -> None:
    opener.send(BATTERY_STATUS, 0, FULL).send(BATTERY_STATUS, 0, 0x55)
    assert opener.text("Battery") == "Unknown"


@pytest.mark.parametrize(
    ("value", "label"), [(FULL, "Full"), (0x55, "Unknown")], ids=["full", "unknown"]
)
def test_a_battery_report_is_logged_with_its_label(
    opener: Opener, capfd: pytest.CaptureFixture[str], value: int, label: str
) -> None:
    opener.send(BATTERY_STATUS, 0, value)
    assert f"Battery state={label}" in capfd.readouterr().out


def test_every_packet_has_the_next_rolling_code(opener: Opener) -> None:
    first = opener.rolling_codes[0]
    count = len(opener.rolling_codes)
    assert count >= len(ANSWERS)
    assert opener.rolling_codes == list(range(first, first + count))


def test_packets_carry_the_client_id_shown(opener: Opener) -> None:
    assert {float(client_id) for client_id in opener.client_ids} == {
        opener.shown("Client ID")
    }
    assert opener.client_ids[0] & 0xFFF == 0x539


def test_only_a_light_command_comes_from_a_wall_controls_id(opener: Opener) -> None:
    """A wall control stops following the lock after a LIGHT from an ID that ends in 0x539."""
    client_id = int(opener.shown("Client ID"))
    opener.client_ids.clear()
    opener.received.clear()
    opener.command("Light", 1).wait(1500)
    opener.command("Lock", 1).wait(1500)
    sent = [packet.command for packet in opener.received]
    assert dict(zip(sent, opener.client_ids, strict=True)) == {
        LIGHT: client_id - 0x539 + 0x908,
        GET_STATUS: client_id,
        LOCK: client_id,
    }


def codes_of(opener: Opener, command: int) -> list[int]:
    return [
        code
        for packet, code in zip(opener.received, opener.rolling_codes, strict=True)
        if packet.command == command
    ]


def switch_light(opener: Opener, times: int) -> Opener:
    for i in range(times):
        opener.command("Light", (i + 1) % 2).wait(1000)
    return opener


def test_light_commands_leave_no_gap_in_the_codes_of_an_id(opener: Opener) -> None:
    """An opener keeps a rolling code for each ID, and ignores a command whose code jumped too far (#1301)."""
    opener.command("Toggle").wait(1000)
    switch_light(opener, 40).command("Toggle").wait(1000)
    codes: dict[int, set[int]] = defaultdict(set)  # a press and its release share one
    for client_id, code in zip(opener.client_ids, opener.rolling_codes, strict=True):
        codes[client_id].add(code)
    assert len(codes) == 2
    assert all(max(ids) - min(ids) == len(ids) - 1 for ids in codes.values())


CHECKED_MS = 10_000  # longer than any check of a light command


def light_commands(opener: Opener) -> list[int]:
    return [packet.nibble for packet in opener.received if packet.command == LIGHT]


@pytest.fixture
def ignores_light(opener: Opener) -> Opener:
    opener.follows_light = False
    opener.received.clear()
    return opener


@pytest.mark.parametrize(
    ("ahead", "sent"),
    [
        pytest.param(0, 1, id="followed"),
        pytest.param(13, 2, id="too far ahead"),
        pytest.param(-1, 2, id="seen once"),
        pytest.param(-5, 3, id="behind"),
        pytest.param(-16, 4, id="far behind"),
    ],
)
def test_an_ignored_light_command_is_sent_again(
    opener: Opener, ahead: int, sent: int
) -> None:
    switch_light(opener, 2)
    opener.light_code -= ahead
    opener.received.clear()
    opener.command("Light", 1).wait(CHECKED_MS)
    assert light_commands(opener) == [1] * sent
    assert opener.answers[Packet(GET_STATUS)].byte2 == LIGHT_ON
    assert opener.shown("Light") == 1


def test_the_light_does_not_flicker_while_a_command_is_sent_again(
    opener: Opener,
) -> None:
    switch_light(opener, 1).light_code += 5
    assert opener.command("Light", 0).wait(CHECKED_MS).shown("Light went off") == 1
    opener.light_code += 5
    opener.command("Light", 1)
    shown = [opener.wait(50).shown("Light went off") for _ in range(CHECKED_MS // 50)]
    assert shown[-1] == 0
    assert shown == sorted(shown, reverse=True)


def test_a_light_command_ignored_for_good_shows_the_openers_state(
    ignores_light: Opener,
) -> None:
    ignores_light.command("Light", 1).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [1] * 4
    assert ignores_light.shown("Light") == 0


@pytest.mark.parametrize(
    "packet",
    [
        pytest.param((OPENINGS, 0, 1, 2), id="openings"),
        pytest.param((PAIRED, 0, 0, 3), id="paired devices"),
        pytest.param((TTC_COUNTDOWN, 0, 1, 44), id="auto close countdown"),
    ],
)
def test_an_answer_to_a_query_leaves_the_light_check_running(
    ignores_light: Opener, packet: tuple[int, ...]
) -> None:
    """The openings are asked for at each CLOSED, when an automation may switch the light off."""
    ignores_light.command("Light", 1).wait(200).send(*packet).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [1] * 4


def test_a_light_command_held_up_is_checked_once_sent(opener: Opener) -> None:
    opener.received.clear()
    opener.line_busy().command("Light", 1).wait(5000).send(*CLOSED_STATUS)
    opener.line_busy(False).wait(CHECKED_MS)
    assert opener.received == [Packet(LIGHT, 1), Packet(GET_STATUS)]
    sent, asked = opener.received_ms[-2:]
    assert asked - sent >= 500
    assert opener.shown("Light") == 1


def test_a_repeated_light_command_held_up_is_called_off_by_a_button(
    ignores_light: Opener,
) -> None:
    ignores_light.command("Light", 1).wait(560).line_busy().wait(3000)
    ignores_light.send(LIGHT, 2).line_busy(False).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [1]
    assert ignores_light.shown("Light") == 0


def test_a_light_command_is_checked_as_often_after_a_busy_line(
    ignores_light: Opener,
) -> None:
    ignores_light.command("Light", 1).wait(100).line_busy().wait(5000)
    ignores_light.line_busy(False).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [1] * 4
    assert ignores_light.shown("Light") == 0


def test_the_light_is_read_after_a_line_stuck_for_10_s(ignores_light: Opener) -> None:
    """The query waiting then is dropped with all else."""
    ignores_light.command("Light", 1).wait(100).line_busy().wait(11_000)
    ignores_light.line_busy(False).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [1]
    assert ignores_light.shown("Light") == 0


def test_a_light_check_without_answers_ends(opener: Opener) -> None:
    del opener.answers[Packet(GET_STATUS)]
    opener.received.clear()
    opener.command("Light", 1).wait(CHECKED_MS)
    assert opener.received == [Packet(LIGHT, 1)] + [Packet(GET_STATUS)] * 4
    opener.send(*CLOSED_STATUS).wait(CHECKED_MS)
    assert light_commands(opener) == [1]
    assert opener.shown("Light") == 0


def test_a_status_from_before_the_check_does_not_decide(opener: Opener) -> None:
    opener.received.clear()
    opener.command("Light", 1).wait(200).send(*CLOSED_STATUS)
    assert opener.shown("Light") == 1
    opener.wait(CHECKED_MS)
    assert opener.received == [Packet(LIGHT, 1), Packet(GET_STATUS)]


@pytest.mark.parametrize(
    ("wait", "received"),
    [
        pytest.param(200, [Packet(LIGHT)], id="before the status is read"),
        pytest.param(560, [Packet(LIGHT), Packet(GET_STATUS)], id="as it is repeated"),
    ],
)
@pytest.mark.parametrize(
    "packet",
    [
        pytest.param((LIGHT, 2), id="light button"),
        pytest.param((MOTION,), id="motion"),
        pytest.param((DOOR_ACTION, 2, 1, 1), id="door button"),
        pytest.param((MOTOR_ON,), id="motor"),
        pytest.param((OBST_1, 0, 0, 1), id="beam"),
        pytest.param((TTC_STATE, 0, TTC_CLOSING_ALERT), id="auto close warning"),
        pytest.param((STATUS, OPENING, BEAM_CLEAR, LIGHT_ON), id="door moves"),
        pytest.param((STATUS, 0, BEAM_CLEAR, LIGHT_ON), id="close warning"),
    ],
)
def test_a_light_switched_otherwise_is_left_alone(
    ignores_light: Opener, wait: int, received: list[Packet], packet: tuple[int, ...]
) -> None:
    ignores_light.answers[Packet(GET_STATUS)] = CLOSED_STATUS._replace(byte2=LIGHT_ON)
    ignores_light.command("Light", 0).wait(wait)
    assert ignores_light.received == received
    ignores_light.send(*packet).wait(CHECKED_MS)
    assert light_commands(ignores_light) == [0]
    assert ignores_light.shown("Light") == 1


def test_a_light_command_is_not_sent_again_after_a_door_press(
    ignores_light: Opener,
) -> None:
    """The opener switches its light on for the door, and flashes it before a close with a warning."""
    ignores_light.answers[Packet(GET_STATUS)] = CLOSED_STATUS._replace(byte2=LIGHT_ON)
    ignores_light.command("Light", 0).wait(200).command("Toggle").wait(CHECKED_MS)
    assert light_commands(ignores_light) == [0]
    assert ignores_light.shown("Light") == 1


def test_a_newer_light_command_is_the_one_checked(opener: Opener) -> None:
    opener.received.clear()
    opener.command("Light", 1).wait(300).command("Light", 0).wait(CHECKED_MS)
    assert opener.received == [Packet(LIGHT, 1), Packet(LIGHT, 0), Packet(GET_STATUS)]
    assert opener.shown("Light") == 0


def light_code_after_restart(library: Path, saved: Path) -> int:
    with boot(library, saved) as firmware:
        after = switch_light(Opener(firmware, ANSWERS).wait(SYNC_MS), 1)
    return codes_of(after, LIGHT)[0]


def test_the_lights_code_survives_a_restart(library: Path, tmp_path: Path) -> None:
    with boot(library, tmp_path) as firmware:
        before = switch_light(Opener(firmware, ANSWERS).wait(SYNC_MS), 20)
        firmware.fw_shut_down()
    ahead = light_code_after_restart(library, tmp_path) - codes_of(before, LIGHT)[-1]
    assert 1 <= ahead <= CODES_AHEAD_ACCEPTED


def test_light_commands_lost_to_a_power_cut_do_not_reuse_codes(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        before = switch_light(Opener(firmware, ANSWERS).wait(SYNC_MS), 1)
        before.wait(SAVED_MS)
        switch_light(before, 5)
    ahead = light_code_after_restart(library, tmp_path) - codes_of(before, LIGHT)[-1]
    assert 1 <= ahead <= CODES_AHEAD_ACCEPTED


def test_restarts_without_a_light_command_do_not_move_its_code(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        before = switch_light(Opener(firmware, ANSWERS).wait(SYNC_MS), 1)
        before.wait(SAVED_MS)
    for _ in range(4):
        with boot(library, tmp_path) as firmware:
            Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
    ahead = light_code_after_restart(library, tmp_path) - codes_of(before, LIGHT)[-1]
    assert 1 <= ahead <= CODES_AHEAD_ACCEPTED


def test_the_lights_code_follows_a_counter_set_by_hand_only_upwards(
    opener: Opener,
) -> None:
    opener.command("Rolling code", 5000)
    switch_light(opener, 1).command("Rolling code", 100)
    switch_light(opener, 1)
    assert codes_of(opener, LIGHT) == [5000, 5001]


def test_light_commands_lost_to_a_power_cut_after_the_update_do_not_reuse_codes(
    library: Path, tmp_path: Path
) -> None:
    """Firmware that had one counter for both sent LIGHT with codes up to it, and up to 5 more can be
    missing from the saved counter."""
    with boot(library, tmp_path) as firmware:
        before = Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
        shared = int(before.shown("Rolling code"))
    assert light_code_after_restart(library, tmp_path) >= shared + 5


def test_a_counter_raised_by_hand_raises_the_lights_code_for_good(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        opener = switch_light(Opener(firmware, ANSWERS).wait(SYNC_MS), 1)
        opener.command("Rolling code", 5000).wait(SAVED_MS)
    assert light_code_after_restart(library, tmp_path) >= 5000


def test_each_board_picks_a_client_id_of_its_own(library: Path, tmp_path: Path) -> None:
    client_ids = set()
    for board in ("a", "b", "c", "d"):  # two alike are possible, all four are not
        saved = tmp_path / board
        saved.mkdir()
        with boot(library, saved) as firmware:
            client_ids.add(Board(firmware).shown("Client ID"))
    assert len(client_ids) > 1


@pytest.mark.parametrize(
    ("client_id", "shown"),
    [
        (0x539, 0x539),
        (0x53A, 0x1539),
        (0x553A, 0x6539),
        (0x7FF538, 0x7FF539),
        (0x7FF539, 0x7FF539),
    ],
)
def test_a_client_id_off_the_steps_is_rounded_up(
    opener: Opener, client_id: int, shown: int
) -> None:
    opener.command("Client ID", client_id)
    assert opener.shown("Client ID") == shown


def test_the_client_id_and_the_rolling_code_survive_a_restart(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        before = Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
    with boot(library, tmp_path) as firmware:
        after = Opener(firmware, ANSWERS).wait(SYNC_MS)
    assert after.client_ids[0] == before.client_ids[0]
    assert after.rolling_codes[0] > before.rolling_codes[-1]


STOPPED_ANSWERS = ANSWERS | {Packet(GET_STATUS): Packet(STATUS, STOPPED, BEAM_CLEAR)}


def set_up(opener: Opener, state: int) -> None:
    """What a test starts from. Not an assert: a known_bug test must not pass for a failed setup."""
    if opener.firmware.door_state() != state:
        raise RuntimeError(f"the setup failed, door {opener.firmware.door_state()}")


def saved_closed_then_opening(firmware: ctypes.CDLL) -> Opener:
    """A door that was closed long enough for that to be saved, and opens now."""
    opener = Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
    opener.send(STATUS, OPENING, BEAM_CLEAR).wait(2400)
    set_up(opener, OPENING)
    return opener


def test_a_door_stopped_during_a_restart_is_not_shown_closed(
    library: Path, tmp_path: Path
) -> None:
    """The door leaves CLOSED, ratgdo restarts, and the door stops partway before ratgdo is back."""
    with boot(library, tmp_path) as firmware:
        saved_closed_then_opening(firmware)
        firmware.fw_shut_down()
    with boot(library, tmp_path) as firmware:
        opener = Opener(firmware, STOPPED_ANSWERS).wait(SYNC_MS)
        assert opener.firmware.door_state() == STOPPED


def test_a_door_stopped_before_a_restart_is_not_shown_closed(
    library: Path, tmp_path: Path
) -> None:
    """Stopped partway for long, on a board that has not learned how long the door opens."""
    with boot(library, tmp_path) as firmware:
        opener = saved_closed_then_opening(firmware)
        opener.send(STATUS, STOPPED, BEAM_CLEAR).wait(SAVED_MS)
        set_up(opener, STOPPED)
    with boot(library, tmp_path) as firmware:
        opener = Opener(firmware, STOPPED_ANSWERS).wait(SYNC_MS)
        assert opener.firmware.door_state() == STOPPED


def test_a_door_stopped_during_a_restart_can_be_closed(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        saved_closed_then_opening(firmware)
        firmware.fw_shut_down()
    with boot(library, tmp_path) as firmware:
        opener = Opener(firmware, STOPPED_ANSWERS).wait(SYNC_MS)
        opener.received.clear()
        opener.command("Door", 0).wait(1000)
        # Without a beam sensor a Close goes out as a TOGGLE: its press and its release
        assert [
            packet for packet in opener.received if packet.command == DOOR_ACTION
        ] == [
            Packet(DOOR_ACTION, 2, 1, 1),
            Packet(DOOR_ACTION, 2, 0, 1),
        ]


def test_a_closed_door_that_answers_stopped_after_a_restart_is_shown_closed(
    library: Path, tmp_path: Path
) -> None:
    """An opener stopped at the closed limit before its motor started answers STOPPED there."""
    with boot(library, tmp_path) as firmware:
        Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
        firmware.fw_shut_down()
    with boot(library, tmp_path) as firmware:
        opener = Opener(firmware, STOPPED_ANSWERS).wait(SYNC_MS)
        assert opener.firmware.door_state() == CLOSED


def test_a_saved_client_id_off_the_steps_is_replaced_for_good(
    library: Path, tmp_path: Path
) -> None:
    """An ID that does not end in 0x539 gives way to a random one. Rounded up, this one would be
    0x7FF539, which is never picked at random."""
    with boot(library, tmp_path) as firmware:
        first = Board(firmware).wait(SAVED_MS).shown("Client ID")
    replace_saved(tmp_path, first, 0x7FF538)
    with boot(library, tmp_path) as firmware:
        replaced = Board(firmware).wait(SAVED_MS).shown("Client ID")
    with boot(library, tmp_path) as firmware:
        after = Board(firmware).shown("Client ID")
    assert int(replaced) & 0xFFF == 0x539
    assert replaced != 0x7FF539
    assert after == replaced


@pytest.mark.parametrize(
    ("name", "value", "sent"),
    [
        ("Light", 1, [(LIGHT, 1), (GET_STATUS,)]),
        ("Light", 0, [(LIGHT, 0), (GET_STATUS,)]),
        ("Lock", 1, [(LOCK, 1)]),
        ("Lock", 0, [(LOCK, 0)]),
        ("Learn", 1, [(LEARN, 0), (LEARN, 1), (GET_STATUS,)]),
        ("Learn", 0, [(LEARN, 0), (LEARN, 0), (GET_STATUS,)]),
        ("Ask for the status", 1, [(GET_STATUS,)]),
        ("Ask for the openings", 1, [(GET_OPENINGS,)]),
        ("Toggle", 1, [(DOOR_ACTION, 2, 1, 1), (DOOR_ACTION, 2, 0, 1)]),
    ],
)
def test_a_command_reaches_the_opener(
    opener: Opener, name: str, value: int, sent: list[tuple[int, ...]]
) -> None:
    opener.received.clear()
    opener.command(name, value).wait(1500)
    assert opener.received == [Packet(*packet) for packet in sent]


def test_the_sync_button_asks_for_everything_unknown_again(silent: Opener) -> None:
    silent.wait(2 * SYNC_FAILS_MS)
    assert silent.shown("Sync failed") == 1
    silent.received.clear()
    silent.command("Sync").wait(SYNC_MS)
    assert set(silent.received) >= SYNC_QUERIES


def test_showing_a_report_sends_no_command(opener: Opener) -> None:
    opener.received.clear()
    opener.send(STATUS, CLOSED, BEAM_CLEAR, LIGHT_ON | LOCKED)
    assert not {LIGHT, LOCK} & opener.commands


def test_the_light_is_left_alone_until_its_state_is_known(silent: Opener) -> None:
    silent.command("Light").wait(SYNC_MS)
    assert LIGHT not in silent.commands


def test_the_hold_switch_asks_first_then_toggles(opener: Opener) -> None:
    opener.received.clear()
    opener.command("Hold").wait(1000)
    assert opener.received == [
        Packet(TTC_GET_STATE, 1),
        Packet(TTC_ACTION, 1, TTC_HOLD_TOGGLE),
    ]
    assert opener.shown("Hold") == 0
    opener.send(TTC_STATE, 0, TTC_ENABLED_HOLDING)
    assert opener.shown("Hold") == 1


def test_the_close_with_warning_button(opener: Opener) -> None:
    opener.send(STATUS, OPEN, BEAM_CLEAR)
    opener.received.clear()
    opener.command("Close with warning").wait(1000)
    assert opener.received == [Packet(DOOR_ACTION, 0, 1), Packet(DOOR_ACTION)]


def test_the_auto_close_time_is_set_and_shown(opener: Opener) -> None:
    assert opener.shown("Auto close time") == TEN_MINUTES_OPTION
    opener.received.clear()
    opener.command("Auto close time", FIVE_MINUTES_OPTION).wait(500)
    assert opener.received == [Packet(TTC_SET_LIMIT, 1, *FIVE_MINUTES)]
    # Until the opener reports the new time, the old one stays
    assert opener.shown("Auto close time") == TEN_MINUTES_OPTION
    opener.send(TTC_LIMIT, 0, *FIVE_MINUTES)
    assert opener.shown("Auto close time") == FIVE_MINUTES_OPTION


def test_the_auto_close_time_is_off_while_auto_close_is_disabled(
    opener: Opener,
) -> None:
    opener.send(TTC_STATE, 0, TTC_DISABLED)
    assert opener.shown("Auto close time") == 0


def test_auto_close_and_battery_are_unknown_until_reported(silent: Opener) -> None:
    silent.wait(SYNC_MS)
    assert (silent.text("Auto close"), silent.text("Battery")) == ("Unknown", "Unknown")


def test_the_log_level_is_normal_after_boot_and_can_be_changed(opener: Opener) -> None:
    assert (opener.shown("Log level"), opener.firmware.log_level()) == (0, 0)
    opener.command("Log level", 1)
    assert (opener.shown("Log level"), opener.firmware.log_level()) == (1, 1)


def test_the_packets_received_are_logged_at_the_verbose_level(
    opener: Opener, capfd: pytest.CaptureFixture[str]
) -> None:
    opener.send(MOTION)
    assert "Handle command" not in capfd.readouterr().out
    opener.command("Log level", 1).send(MOTION)
    assert "Handle command: MOTION" in capfd.readouterr().out


def test_the_numbers_are_in_the_config_dump(
    silent: Opener, capfd: pytest.CaptureFixture[str]
) -> None:
    silent.wait(SYNC_MS)
    out = capfd.readouterr().out
    assert "RATGDO Client ID 'Client ID'" in out
    assert "RATGDO Rolling Code Counter 'Rolling code'" in out


def test_the_line_is_released_for_a_restart(opener: Opener) -> None:
    assert not opener.firmware.fw_line_released()
    opener.firmware.fw_shut_down()
    assert opener.firmware.fw_line_released()


@pytest.mark.parametrize(
    ("level", "logged"), [(0, False), (1, True)], ids=["normal", "verbose"]
)
def test_junk_on_the_line_is_logged_at_the_verbose_level(
    opener: Opener, capfd: pytest.CaptureFixture[str], level: int, logged: bool
) -> None:
    opener.command("Log level", level).send_bytes(b"\xff").send(STATUS, OPEN)
    assert opener.firmware.door_state() == OPEN
    assert ("Ignoring byte (0): FF" in capfd.readouterr().out) == logged


def test_a_command_waits_while_the_line_is_busy(opener: Opener) -> None:
    opener.received.clear()
    opener.line_busy().command("Lock").wait(1000)
    assert not opener.received
    assert opener.line_busy(False).wait(1000).received == [Packet(LOCK, 1)]


def test_a_line_busy_for_10_seconds_drops_the_commands(opener: Opener) -> None:
    opener.received.clear()
    opener.line_busy().command("Lock").wait(11_000)
    assert LOCK not in opener.line_busy(False).wait(1000).commands
