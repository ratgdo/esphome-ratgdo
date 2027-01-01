"""Security+ 2.0: a Close the opener warns of first (#665). The opener sounds a warning and flashes its light for
about 9 s, then closes the door. Until then it reports nothing and a status query says OPEN."""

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
)
from .test_secplus2_mashing import TRAVEL_MS, Opener, presses

WARNED_CLOSE_PACKET = press_packet(CLOSE, byte2=0)
WARNING_MS = 8400  # the longest measured, less what a close takes to start without one
CANCEL_STATUS_MS = 1200  # from the press that ends the warning to the opener's OPEN
START_MS = 1100  # from a press to the STATUS with the move
IN_THE_WARNING_MS = [500, 3000, 8000]


class WarningOpener(Opener):
    """An opener as on the bench: any door press during the warning ends it, and the door stays open."""

    def __init__(
        self, door: Door, state: str = "OPEN", *, sensors: bool = True
    ) -> None:
        super().__init__(door, state, sensors=sensors, status_delay_ms=START_MS)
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


def known(door: Door) -> Door:
    """A door with obstruction sensors and its durations learned."""
    return door.obstruction_sensor().durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)


@pytest.fixture
def opener(sp2: Door) -> WarningOpener:
    return WarningOpener(known(sp2))


def test_the_opener_is_asked_to_warn(opener: WarningOpener) -> None:
    opener.door.close_with_warning()
    opener.run(WARNING_MS)
    assert opener.door.state == "OPEN"
    opener.run(2 * TRAVEL_MS)
    assert opener.door.state == "CLOSED", opener.door.trace()
    assert presses(opener.door, 0) == [CLOSE]  # the release is the press with byte1 0
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]


def test_a_closed_door_is_asked_to_close_as_a_plain_close_does(sp2: Door) -> None:
    """The state shown can be wrong."""
    known(sp2).sp2_status("CLOSED")
    sp2.close_with_warning().wait(1000)
    assert pressed(sp2) == [WARNED_CLOSE_PACKET]
    assert sp2.state == "CLOSED"


def test_the_opener_is_not_asked_anything_during_the_warning(
    opener: WarningOpener,
) -> None:
    opener.door.close_with_warning()
    opener.run(1000)
    mark = opener.door.mark()
    opener.run(WARNING_MS - 1000)
    assert opener.door.transmits(mark) == []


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
    opener.door.close_with_warning()
    opener.run(after_ms)
    command(opener.door)
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET, press_packet(action)]
    assert opener.position == 1.0
    assert opener.door.state == "OPEN"


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
@pytest.mark.parametrize("close", [Door.close, Door.close_with_warning])
def test_a_second_close_during_the_warning_is_not_sent(
    opener: WarningOpener, close: Callable[[Door], Door], after_ms: int
) -> None:
    """The opener would take it for a Stop."""
    opener.door.close_with_warning()
    opener.run(after_ms)
    close(opener.door)
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET]
    assert opener.door.state == "CLOSED"


def test_a_stop_goes_out_after_the_opener_said_open_during_the_warning(
    opener: WarningOpener,
) -> None:
    opener.door.close_with_warning()
    opener.run(3000)
    opener.door.sp2_status("OPEN")
    opener.door.stop()
    opener.run(2 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET, press_packet(STOP)]
    assert opener.position == 1.0


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
@pytest.mark.parametrize(
    ("close", "packet"),
    [
        (Door.close, press_packet(CLOSE)),
        (Door.close_with_warning, WARNED_CLOSE_PACKET),
    ],
    ids=["close", "close with warning"],
)
def test_a_close_after_the_warning_was_stopped(
    opener: WarningOpener,
    close: Callable[[Door], Door],
    packet: str,
    after_ms: int,
) -> None:
    """It waits for the door to stop, and is then sent as the kind of Close it was."""
    opener.door.close_with_warning()
    opener.run(after_ms)
    opener.door.stop()
    opener.run(500)
    close(opener.door)
    opener.run(4 * TRAVEL_MS)
    assert pressed(opener.door) == [WARNED_CLOSE_PACKET, press_packet(STOP), packet]
    assert opener.door.state == "CLOSED", opener.door.trace()


def test_an_opening_door_is_stopped_before_the_warning(sp2: Door) -> None:
    opener = WarningOpener(known(sp2), "CLOSED")
    sp2.open()
    opener.run(4000)
    sp2.close_with_warning()
    opener.run(4 * TRAVEL_MS)
    assert pressed(sp2) == [
        press_packet(OPEN),
        press_packet(STOP),
        WARNED_CLOSE_PACKET,
    ]
    assert sp2.state == "CLOSED"


@pytest.mark.parametrize(
    ("command", "packet"),
    [
        (Door.close, press_packet(CLOSE)),
        (Door.stop, None),
        (Door.toggle, press_packet(TOGGLE)),
        (lambda door: door.position(0.5), press_packet(CLOSE)),
    ],
    ids=["close", "stop", "toggle", "position"],
)
def test_a_later_command_replaces_one_not_sent_yet(
    sp2: Door, command: Callable[[Door], Door], packet: str | None
) -> None:
    known(sp2).sp2_status("OPEN")
    sp2.line_busy()
    command(sp2.close_with_warning())
    sp2.free_line(1000)
    assert pressed(sp2) == [packet] * (packet is not None)


def test_the_warning_replaces_a_close_not_sent_yet(sp2: Door) -> None:
    known(sp2).sp2_status("OPEN")
    sp2.line_busy()
    sp2.close().close_with_warning()
    sp2.free_line(1000)
    assert pressed(sp2) == [WARNED_CLOSE_PACKET]


def test_a_button_press_while_the_door_closes_does_nothing_later(
    opener: WarningOpener,
) -> None:
    opener.door.close()
    opener.run(3000)
    opener.door.close_with_warning()
    opener.run(2 * TRAVEL_MS)
    opener.door.open()
    opener.run(2 * TRAVEL_MS)
    opener.door.close()
    opener.run(1000)
    assert pressed(opener.door) == [
        press_packet(CLOSE),
        press_packet(OPEN),
        press_packet(CLOSE),
    ]


def test_a_close_the_opener_ignored_can_be_sent_again(sp2: Door) -> None:
    known(sp2).sp2_status("OPEN")
    sp2.close_with_warning().wait(13_000)
    sp2.sp2_status("OPEN")
    sp2.close_with_warning().wait(1000)
    assert pressed(sp2) == [WARNED_CLOSE_PACKET] * 2


def test_it_is_never_sent_as_a_toggle(sp2: Door) -> None:
    """Without obstruction sensors a Close is, and a TOGGLE gives no warning."""
    sp2.sp2_status("OPEN")
    sp2.close_with_warning().wait(1000)
    assert pressed(sp2) == [WARNED_CLOSE_PACKET]


def test_a_lost_closing_report_is_asked_for(sp2: Door) -> None:
    known(sp2).sp2_status("OPEN")
    sp2.close_with_warning().wait(11_000)
    mark = sp2.mark()
    sp2.wait(1500)
    assert sp2.transmits(mark, codes=False) == [STATUS_QUERY_PACKET]


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
def test_a_move_to_a_position_during_the_warning_ends_it_first(
    opener: WarningOpener, after_ms: int
) -> None:
    opener.door.close_with_warning()
    opener.run(after_ms)
    opener.door.position(0.5)
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door) == [
        WARNED_CLOSE_PACKET,
        press_packet(STOP),
        press_packet(CLOSE),
        press_packet(STOP),
    ]
    assert opener.position == pytest.approx(0.5, abs=0.1)


def test_the_closing_delay_does_not_hold_it_back(sp2_delay: Door) -> None:
    """One warning is enough."""
    opener = WarningOpener(known(sp2_delay).closing_delay(30))
    sp2_delay.close_with_warning()
    opener.run(500)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET]
    opener.run(3 * TRAVEL_MS)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET]
    assert sp2_delay.state == "CLOSED"


@pytest.mark.parametrize(
    "held_back",
    [Door.close, Door.toggle, lambda door: door.position(0.5)],
    ids=["close", "toggle", "position"],
)
def test_it_replaces_what_the_closing_delay_holds_back(
    sp2_delay: Door, held_back: Callable[[Door], Door]
) -> None:
    opener = WarningOpener(known(sp2_delay).closing_delay(5))
    held_back(sp2_delay)
    opener.run(2000)
    sp2_delay.close_with_warning()
    opener.run(500)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET]
    opener.run(3 * TRAVEL_MS)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET]
    assert sp2_delay.state == "CLOSED"


def test_the_next_close_is_held_back_again(sp2_delay: Door) -> None:
    opener = WarningOpener(known(sp2_delay).closing_delay(5))
    sp2_delay.close_with_warning()
    opener.run(3000)
    sp2_delay.stop()
    opener.run(5000)
    sp2_delay.close()
    opener.run(4900)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET, press_packet(STOP)]
    opener.run(200)
    assert pressed(sp2_delay)[-1] == press_packet(CLOSE)


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
def test_the_closing_delay_does_not_hold_back_a_toggle_that_ends_the_warning(
    sp2_delay: Door, after_ms: int
) -> None:
    opener = WarningOpener(known(sp2_delay).closing_delay(30))
    sp2_delay.close_with_warning()
    opener.run(after_ms)
    sp2_delay.toggle()
    opener.run(4 * TRAVEL_MS)
    assert pressed(sp2_delay) == [WARNED_CLOSE_PACKET, press_packet(TOGGLE)]
    assert opener.position == 1.0


def test_the_closing_delay_does_not_hold_back_a_toggle_right_after_a_close(
    sp2_delay: Door,
) -> None:
    """The Close went out, and the door is about to move."""
    opener = WarningOpener(known(sp2_delay).closing_delay(5))
    sp2_delay.close()
    opener.run(5500)
    assert sp2_delay.state == "OPEN"
    sp2_delay.toggle()
    opener.run(500)
    assert pressed(sp2_delay) == [press_packet(CLOSE), press_packet(TOGGLE)]


@pytest.mark.parametrize("after_ms", IN_THE_WARNING_MS)
@pytest.mark.parametrize(
    "cancel", [Door.stop, Door.open, Door.toggle], ids=["stop", "open", "toggle"]
)
def test_the_door_can_be_closed_soon_after_the_warning_was_ended(
    opener: WarningOpener, cancel: Callable[[Door], Door], after_ms: int
) -> None:
    opener.door.close_with_warning()
    opener.run(after_ms)
    cancel(opener.door)
    opener.run(500)
    opener.door.close()
    opener.run(3 * TRAVEL_MS)
    assert pressed(opener.door)[-1] == press_packet(CLOSE), opener.door.trace()
    assert opener.door.state == "CLOSED"
