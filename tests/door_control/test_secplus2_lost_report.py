"""Security+ 2.0: the opener reports each new door state once, and a report can get lost on the wire.
ratgdo then asks for the state itself, so a moving door is not shown at rest for the whole move, nor
as CLOSED when it stops halfway later. A door stopped before ratgdo asked still is: its STOPPED looks
the same as that of a door that never left."""

from __future__ import annotations

from collections.abc import Callable

import pytest

from .door import Door, status_queries
from .test_secplus2_mashing import TRAVEL_MS, Opener, far_garage

# Until ratgdo has asked and the opener has answered
ASKED_MS = 3600


class LosesReports(Opener):
    """The first `lose` reports of a new state do not reach ratgdo."""

    def __init__(self, door: Door, state: str, *, lose: int = 1) -> None:
        super().__init__(door, state, sensors=True)
        self.lose = lose
        door.durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000).obstruction_sensor()

    def run(self, ms: int) -> None:
        for _ in range(ms // 10):
            if self.lose and self.report_at == self.door.now + 10:
                self.report_at = None
                self.reported = self.state
                self.lose -= 1
            super().run(10)


@pytest.mark.parametrize("command", [Door.open, Door.toggle])
def test_door_whose_opening_was_lost_is_shown_opening(
    sp2: Door, command: Callable[[Door], Door]
) -> None:
    opener = LosesReports(sp2, "CLOSED")
    command(sp2)
    opener.run(ASKED_MS)
    assert sp2.state == "OPENING", sp2.trace()
    sp2.stop()
    opener.run(3000)
    assert opener.state == "STOPPED"
    assert sp2.state == "STOPPED", sp2.trace()


@pytest.mark.parametrize("motor_on_ms", [900, 2100])
def test_a_motor_on_does_not_put_off_the_read(sp2: Door, motor_on_ms: int) -> None:
    opener = LosesReports(sp2, "CLOSED")
    sp2.open()
    opener.run(motor_on_ms)
    sp2.sp2_motor_on()
    opener.run(ASKED_MS - motor_on_ms)
    assert sp2.state == "OPENING", sp2.trace()


@pytest.mark.parametrize("late_ms", [100, 500, 1000])
def test_a_report_from_before_the_press_does_not_call_the_read_off(
    sp2: Door, late_ms: int
) -> None:
    """The opener answers another query with CLOSED just before it starts, then OPENING is lost."""
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(late_ms).sp2_status("CLOSED").wait(ASKED_MS)
    assert status_queries(sp2, m) == 1, sp2.trace(m)


def test_door_whose_closing_was_lost_is_shown_closing(sp2: Door) -> None:
    opener = LosesReports(sp2, "OPEN")
    sp2.close()
    opener.run(ASKED_MS)
    assert sp2.state == "CLOSING", sp2.trace()


def test_stop_whose_report_was_lost_is_shown_stopped(sp2: Door) -> None:
    opener = LosesReports(sp2, "CLOSED", lose=0)
    sp2.open()
    opener.run(4000)
    opener.lose = 1
    sp2.stop()
    opener.run(ASKED_MS)
    assert sp2.state == "STOPPED", sp2.trace()


def test_move_from_the_wall_whose_report_was_lost_is_shown_after_the_motor_on(
    sp2: Door,
) -> None:
    opener = LosesReports(sp2, "CLOSED", lose=0)
    opener.run(4000)
    opener.state = opener.last_move = "OPENING"
    opener.reported = "OPENING"  # lost
    sp2.sp2_motor_on()
    opener.run(ASKED_MS)
    assert sp2.state == "OPENING", sp2.trace()


def full_move(door: Door, state: str, command: Callable[[Door], Door], lose: int):
    """The duration lines logged for a full move with none known yet."""
    opener = LosesReports(door, state, lose=lose)
    door.durations(0, 0)
    opener.run(4000)
    mark = door.mark()
    command(door)
    opener.run(TRAVEL_MS + 6000)
    return opener, [e.text for e in door.since(mark) if "duration:" in e.text]


@pytest.mark.parametrize(
    ("state", "command"), [("CLOSED", Door.open), ("OPEN", Door.close)]
)
def test_a_move_whose_start_was_lost_teaches_no_duration(
    sp2: Door, state: str, command: Callable[[Door], Door]
) -> None:
    """It is seen about 3 s late, and the duration is learned only once."""
    _, learned = full_move(sp2, state, command, lose=1)
    assert learned == [], sp2.trace()


def test_the_next_move_after_a_lost_report_teaches_its_duration(sp2: Door) -> None:
    opener, _ = full_move(sp2, "CLOSED", Door.open, lose=1)
    mark = sp2.mark()
    sp2.close()
    opener.run(TRAVEL_MS + 6000)
    sp2.open()
    opener.run(TRAVEL_MS + 6000)
    learned = [e.text for e in sp2.since(mark) if "duration:" in e.text]
    seconds = [float(line.split()[-1].rstrip("s")) for line in learned]
    assert seconds == pytest.approx([TRAVEL_MS / 1000] * 2, abs=0.6), sp2.trace(mark)


def test_nothing_is_asked_when_the_report_comes(sp2: Door) -> None:
    opener = LosesReports(sp2, "CLOSED", lose=0)
    m = sp2.mark()
    sp2.open()
    opener.run(900)
    sp2.sp2_motor_on()
    opener.run(TRAVEL_MS + 4000)
    assert sp2.state == "OPEN", sp2.trace(m)
    assert status_queries(sp2, m) == 0, sp2.trace(m)


def test_nothing_is_asked_of_an_opener_that_starts_late(sp2: Door) -> None:
    """The Far Garage opener starts its motor 2.1 s after an OPEN."""
    opener, m = far_garage(sp2, True)
    sp2.open()
    opener.run(5000)
    assert sp2.state == "OPENING", sp2.trace(m)
    assert status_queries(sp2, m) == 0, sp2.trace(m)


def test_an_open_the_opener_ignores_leaves_the_door_closed(sp2: Door) -> None:
    sp2.obstruction_sensor().sp2_status("CLOSED")
    m = sp2.mark()
    sp2.open().wait(ASKED_MS).sp2_status("CLOSED").wait(5000)
    assert sp2.state == "CLOSED", sp2.trace(m)
    assert status_queries(sp2, m) == 1, sp2.trace(m)


def test_a_door_that_starts_after_the_read_still_gets_its_position_stop(
    sp2: Door,
) -> None:
    """The answer to the read is CLOSED while the opener has not started yet: the move goes on."""
    sp2.obstruction_sensor().durations(12, 12).sp2_status("CLOSED")
    m = sp2.mark()
    sp2.position(0.5).wait(3400).sp2_status("CLOSED").wait(1000).sp2_status(
        "OPENING"
    ).wait(9000)
    assert sp2.actions(m) == ["OPEN", "STOP"], sp2.trace(m)
