"""Security+ 2.0 as a whole board: the opener's packets to the entities, the sync after boot, and the
client ID and rolling code of what ratgdo sends."""

from __future__ import annotations

import ctypes
from pathlib import Path
from typing import NamedTuple

import pytest

from tests.door_control.door import (
    BATTERY_STATUS,
    DOOR_ACTION,
    GET_OPENINGS,
    GET_PAIRED_DEVICES,
    GET_STATUS,
    LIGHT,
    OBST_1,
    TTC_COUNTDOWN,
    TTC_GET_STATE,
    TTC_LIMIT,
    TTC_STATE,
)

from .firmware import (
    CLOSED,
    MINUTE_MS,
    OPEN,
    OPENING,
    SAVED_MS,
    Line,
    boot,
    secplus_yaml,
    state,
)

YAML = (
    secplus_yaml("secplusv2")
    + """  - {platform: ratgdo, type: motor, name: Motor}
  - {platform: ratgdo, type: light_button, name: Light button}
sensor:
  - {platform: ratgdo, type: openings, name: Openings}
  - {platform: ratgdo, type: paired_devices_total, name: Paired}
  - {platform: ratgdo, type: paired_devices_remotes, name: Remotes}
  - {platform: ratgdo, type: paired_devices_keypads, name: Keypads}
  - {platform: ratgdo, type: paired_devices_wall_controls, name: Wall controls}
  - {platform: ratgdo, type: paired_devices_accessories, name: Accessories}
  - {platform: ratgdo, type: ttc_limit, name: Auto close limit}
number:
  - {platform: ratgdo, type: client_id, id: client_id, name: Client ID}
  - {platform: ratgdo, type: rolling_code_counter, name: Rolling code}
"""
)

PACKET_LENGTH = 19
OPENER_ID = 0x12345678
SYNC_MS = 5000
SYNC_TIMEOUT_MS = 30_000


class Packet(NamedTuple):
    command: int
    nibble: int = 0
    byte1: int = 0
    byte2: int = 0


# The packets only the opener sends that door.py does not have
STATUS = 0x081
MOTOR_ON, MOTION = 0x284, 0x285
PAIRED = 0x308
OPENINGS = 0x48C

FULL = 8  # the battery
COUNTING = 2  # the auto close
BEAM_CLEAR = 0x40  # byte1 of a STATUS
LIGHT_ON, LEARNING = 0b10, 0b100000  # byte2 of a STATUS
CLOSED_STATUS = Packet(STATUS, CLOSED, BEAM_CLEAR, 0)

ANSWERS = {
    Packet(GET_STATUS): CLOSED_STATUS,
    Packet(GET_OPENINGS): Packet(OPENINGS, 0, 0x01, 0x02),
    **{
        Packet(GET_PAIRED_DEVICES, kind): Packet(PAIRED, kind, 0, 5 - kind)
        for kind in range(5)
    },
}


class Opener(Line):
    """The opener. It answers what answers has."""

    def __init__(self, firmware: ctypes.CDLL, answers: dict[Packet, Packet]) -> None:
        super().__init__(firmware)
        self.answers = answers
        self.received: list[Packet] = []
        self.rolling_codes: list[int] = []
        self.client_ids: list[int] = []
        firmware.encode_wireline.argtypes = [
            ctypes.c_uint32,
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.c_char_p,
        ]
        firmware.set_client_id.argtypes = [ctypes.c_float]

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
        self.rolling_codes.append(rolling.value)
        self.client_ids.append(fixed.value & 0xFFFFFFFF)
        if packet in self.answers:
            self.put(self.wire(self.answers[packet]))

    def heard(self, data: bytes) -> None:
        for start in range(0, len(data), PACKET_LENGTH):
            self._take(data[start : start + PACKET_LENGTH])


@pytest.fixture
def opener(firmware: ctypes.CDLL) -> Opener:
    """An opener that answered everything asked after boot."""
    return Opener(firmware, ANSWERS).wait(SYNC_MS)


def test_the_sync_fills_every_value(opener: Opener) -> None:
    assert opener.firmware.door_state() == CLOSED
    assert opener.shown("Openings") == 0x0102
    assert TTC_GET_STATE in {packet.command for packet in opener.received}
    names = ("Paired", "Remotes", "Keypads", "Wall controls", "Accessories")
    assert [opener.shown(name) for name in names] == [5, 4, 3, 2, 1]


def test_nothing_more_is_asked_once_synced(opener: Opener) -> None:
    opener.received.clear()
    opener.wait(SYNC_TIMEOUT_MS)
    assert not set(opener.received) & set(ANSWERS)
    assert opener.shown("Sync failed") is None


def test_the_sync_fails_after_30_seconds_without_an_answer(
    firmware: ctypes.CDLL,
) -> None:
    opener = Opener(firmware, {}).wait(SYNC_TIMEOUT_MS)
    assert opener.shown("Sync failed") is None
    assert set(opener.received) >= set(ANSWERS)
    # Every 0.75 s at first, then the wait grows by half after every third try
    assert opener.received.count(Packet(GET_STATUS)) == 15
    opener.wait(SYNC_TIMEOUT_MS // 2)
    assert opener.shown("Sync failed") == 1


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
        ((TTC_LIMIT, 0, 0x01, 0x2C), "Auto close limit", 300),
    ],
)
def test_a_packet_reaches_its_entity(
    opener: Opener, packet: tuple[int, ...], name: str, value: float
) -> None:
    assert opener.shown(name) != value
    opener.send(*packet)
    assert opener.shown(name) == value


def test_a_status_holds_door_light_lock_and_beam(opener: Opener) -> None:
    fw = opener.firmware
    assert (fw.light_state(), fw.lock_state(), fw.learn_state()) == (0, 0, 0)
    assert opener.shown("Obstruction") == 0
    opener.send(STATUS, OPENING, 0, 0b100011)
    assert fw.door_state() == OPENING
    assert (fw.light_state(), fw.lock_state(), fw.learn_state()) == (1, 1, 1)
    assert opener.shown("Obstruction") == 1


def test_openings_not_asked_for_count_only_once_the_number_is_known(
    firmware: ctypes.CDLL,
) -> None:
    opener = Opener(firmware, {}).wait(SYNC_MS).send(OPENINGS, 1, 0, 7)
    assert opener.shown("Openings") != 7
    opener.send(OPENINGS, 0, 0, 7).send(OPENINGS, 1, 0, 8)
    assert opener.shown("Openings") == 8


@pytest.mark.parametrize(
    ("before", "action", "light"),
    [(LIGHT_ON, 0, 0), (0, 1, 1), (LIGHT_ON, 2, 0), (0, 2, 1)],
)
def test_a_light_command_of_a_wall_control_shows_at_once(
    opener: Opener, before: int, action: int, light: int
) -> None:
    opener.send(STATUS, CLOSED, BEAM_CLEAR, before).send(LIGHT, action)
    assert opener.firmware.light_state() == light


def test_the_button_is_released_again(opener: Opener) -> None:
    opener.send(DOOR_ACTION, 0, 1).send(DOOR_ACTION, 0, 0)
    assert opener.shown("Button") == 0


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


def test_the_auto_close_state_and_countdown_show(opener: Opener) -> None:
    opener.send(TTC_STATE, 0, COUNTING).send(TTC_COUNTDOWN, 0, 0x01, 0x04)
    assert opener.firmware.ttc_state() == COUNTING
    assert opener.firmware.ttc_countdown() == 0x0104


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
    assert opener.firmware.battery_state() == FULL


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


def test_each_board_picks_a_client_id_of_its_own(library: Path, tmp_path: Path) -> None:
    client_ids = set()
    for board in ("a", "b", "c", "d"):  # two alike are possible, all four are not
        saved = tmp_path / board
        saved.mkdir()
        with boot(library, saved) as firmware:
            client_ids.add(state(firmware, "Client ID"))
    assert len(client_ids) > 1


def test_a_client_id_off_the_steps_is_rounded_up(opener: Opener) -> None:
    opener.firmware.set_client_id(0x5539 + 1)
    assert opener.shown("Client ID") == 0x6539


def test_the_client_id_and_the_rolling_code_survive_a_restart(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        before = Opener(firmware, ANSWERS).wait(SYNC_MS + SAVED_MS)
    with boot(library, tmp_path) as firmware:
        after = Opener(firmware, ANSWERS).wait(SYNC_MS)
    assert after.client_ids[0] == before.client_ids[0]
    assert after.rolling_codes[0] > before.rolling_codes[-1]
