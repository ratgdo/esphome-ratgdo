"""Security+ 2.0: a Close the opener warns of first (#665). The opener sounds a warning and flashes its light for about
9 s, then closes the door. Until then it reports nothing and a status query says OPEN."""

from __future__ import annotations

from collections.abc import Callable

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
    release_packet,
)
from .test_secplus2_mashing import TRAVEL_MS, Opener

# The press of a Close the opener warns of first, and its release
WARNED_CLOSE_PACKET = press_packet(CLOSE).replace("byte2=1", "byte2=0")
WARNED_CLOSE_RELEASE_PACKET = release_packet(CLOSE).replace("byte2=1", "byte2=0")

WARNING_MS = 8400  # the longest measured, less what a close takes to start without one
CANCEL_STATUS_MS = 1200  # from the press that ends the warning to the opener's OPEN
START_MS = 1100  # from a press to the STATUS with the move
IN_THE_WARNING_MS = [500, 3000, 8000]


class WarningOpener(Opener):
    """An opener as on the bench: any door press during the warning ends it, and the door stays open."""

    def __init__(self, door: Door, *, sensors: bool = True) -> None:
        super().__init__(door, "OPEN", sensors=sensors, status_delay_ms=START_MS)
        self.closes_at: int | None = None

    def receive(self, packet: str) -> None:
        if self.closes_at is not None:
            self.closes_at = None
            self.reported = ""  # reported although it did not change
            self.report_at = self.door.now + CANCEL_STATUS_MS
        elif packet.startswith(WARNED_CLOSE_PACKET):
            self.closes_at = self.door.now + WARNING_MS
        else:
            super().receive(packet)

    def run(self, ms: int) -> None:
        for _ in range(ms // 10):
            super().run(10)
            if self.closes_at is not None and self.door.now >= self.closes_at:
                self.closes_at = None
                self.press(CLOSE)


def warned(door: Door) -> Door:
    """The door open, its durations known and the switch on."""
    return (
        door.obstruction_sensor()
        .durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)
        .close_warning()
    )


@pytest.fixture
def opener(sp2: Door) -> WarningOpener:
    return WarningOpener(warned(sp2))


def test_the_opener_is_asked_to_warn(opener: WarningOpener) -> None:
    opener.door.close()
    opener.run(WARNING_MS)
    assert opener.door.state == "OPEN"
    opener.run(2 * TRAVEL_MS)
    assert opener.door.state == "CLOSED", opener.door.trace()
    sent = opener.door.transmits(codes=False)
    assert [packet for packet in sent if packet.startswith("DOOR_ACTION")] == [
        WARNED_CLOSE_PACKET,
        WARNED_CLOSE_RELEASE_PACKET,
    ]


def test_the_opener_is_not_asked_anything_during_the_warning(
    opener: WarningOpener,
) -> None:
    opener.door.close()
    opener.run(1000)
    mark = opener.door.mark()
    opener.run(WARNING_MS - 1000)
    assert opener.door.transmits(mark) == []


def test_a_close_is_sent_at_once_with_the_switch_off(opener: WarningOpener) -> None:
    opener.door.close_warning(False).close()
    opener.run(1000)
    sent = opener.door.transmits(codes=False)
    assert sent == [press_packet(CLOSE), release_packet(CLOSE)]


def test_an_open_is_sent_as_ever(sp2: Door) -> None:
    warned(sp2).sp2_status("CLOSED")
    sp2.open().wait(1000)
    assert sp2.transmits(codes=False) == [press_packet(OPEN), release_packet(OPEN)]


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
@pytest.mark.parametrize(
    ("command", "action"),
    [(Door.stop, STOP), (Door.open, OPEN), (Door.toggle, TOGGLE)],
    ids=["stop", "open", "toggle"],
)
def test_a_command_during_the_warning_keeps_the_door_open(
    opener: WarningOpener,
    command: Callable[[Door], Door],
    action: int,
    after_ms: int,
) -> None:
    opener.door.close()
    opener.run(after_ms)
    command(opener.door)
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET, press_packet(action)]
    assert opener.position == 1.0
    assert opener.door.state == "OPEN"


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
def test_a_second_close_during_the_warning_is_not_sent(
    opener: WarningOpener, after_ms: int
) -> None:
    """The opener would take it for a Stop."""
    opener.door.close()
    opener.run(after_ms)
    opener.door.close()
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]
    assert opener.door.state == "CLOSED"


def test_a_stop_goes_out_after_the_opener_said_open_during_the_warning(
    opener: WarningOpener,
) -> None:
    opener.door.close()
    opener.run(3000)
    opener.door.sp2_status("OPEN")
    opener.door.stop()
    opener.run(2 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET, press_packet(STOP)]
    assert opener.position == 1.0


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
def test_a_close_after_a_stop_warns_again(opener: WarningOpener, after_ms: int) -> None:
    opener.door.close()
    opener.run(after_ms)
    opener.door.stop()
    opener.run(500)
    opener.door.close()
    opener.run(4 * TRAVEL_MS)
    assert pressed(opener.door) == [
        WARNED_CLOSE_PACKET,
        press_packet(STOP),
        WARNED_CLOSE_PACKET,
    ]
    assert opener.door.state == "CLOSED", opener.door.trace()


def test_a_close_the_opener_ignored_can_be_sent_again(sp2: Door) -> None:
    warned(sp2).sp2_status("OPEN")
    sp2.close().wait(13_000)
    sp2.sp2_status("OPEN")
    sp2.close().wait(1000)
    assert pressed(sp2) == [WARNED_CLOSE_PACKET] * 2


def test_a_toggle_of_the_open_door_warns(opener: WarningOpener) -> None:
    opener.door.toggle()
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]
    assert opener.door.state == "CLOSED"


def test_a_toggle_of_the_closed_door_opens_it(sp2: Door) -> None:
    warned(sp2).sp2_status("CLOSED")
    sp2.toggle().wait(1000)
    assert pressed(sp2) == [press_packet(TOGGLE)]


@pytest.mark.parametrize("command", [Door.close, Door.toggle], ids=["close", "toggle"])
def test_no_warning_without_obstruction_sensors(
    sp2: Door, command: Callable[[Door], Door]
) -> None:
    """Openers without them ignore a CLOSE."""
    opener = WarningOpener(sp2.close_warning(), sensors=False)
    command(sp2)
    opener.run(1000)
    assert pressed(sp2) == [press_packet(TOGGLE)]


def test_a_lost_closing_report_is_asked_for(sp2: Door) -> None:
    warned(sp2).sp2_status("OPEN")
    sp2.close().wait(11_000)
    mark = sp2.mark()
    sp2.wait(1500)
    assert sp2.transmits(mark, codes=False) == [STATUS_QUERY_PACKET]


def stopped_at(opener: WarningOpener) -> float:
    """Where a move down to the middle of the travel ends."""
    opener.door.position(0.5)
    opener.run(3 * TRAVEL_MS)
    assert opener.door.state == "STOPPED", opener.door.trace()
    return opener.position


def test_a_move_to_a_position_ends_there_with_the_warning_too(
    sp2: Door, sp2_delay: Door
) -> None:
    with_warning = stopped_at(WarningOpener(warned(sp2)))
    without = stopped_at(WarningOpener(warned(sp2_delay).close_warning(False)))
    assert pressed(sp2) == [WARNED_CLOSE_PACKET, press_packet(STOP)]
    assert with_warning == pytest.approx(without, abs=0.02)


def test_a_close_during_the_warning_of_a_move_to_a_position_closes_the_door(
    opener: WarningOpener,
) -> None:
    opener.door.position(0.5)
    opener.run(3000)
    opener.door.close()
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]
    assert opener.door.state == "CLOSED"


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
def test_a_move_to_a_position_during_the_warning_warns_again(
    opener: WarningOpener, after_ms: int
) -> None:
    opener.door.close()
    opener.run(after_ms)
    stopped_at(opener)
    assert pressed(opener.door) == [
        WARNED_CLOSE_PACKET,
        press_packet(STOP),
        WARNED_CLOSE_PACKET,
        press_packet(STOP),
    ]


def test_the_warning_comes_after_the_closing_delay(sp2_delay: Door) -> None:
    opener = WarningOpener(warned(sp2_delay).closing_delay(5))
    sp2_delay.close()
    opener.run(4900)
    assert pressed(opener.door) == []
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]
    assert sp2_delay.state == "CLOSED"
