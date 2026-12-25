"""Security+ 2.0 button mashing: the same door, light or lock button pressed several times in a
row, while the line is busy (the presses queue) and while it is free. A simulated opener answers
each door press it receives with the door's new state, so every case checks both the packets that
went out and where the door ends up."""

from __future__ import annotations

from collections.abc import Callable
import itertools

import pytest

from .door import (
    CLOSE,
    OPEN,
    STOP,
    TOGGLE,
    Door,
    press_nibble,
    press_packet,
    release_packet,
)

TRAVEL_MS = 10000  # a full move, soft stop included
SOFT_STOP = 0.05  # the last part of a move, run at a third of the speed
SPEED = (
    1 - SOFT_STOP + 3 * SOFT_STOP
) / TRAVEL_MS  # of the travel per ms, outside the soft stop
STATUS_DELAY_MS = (
    300  # from a press reaching the opener to its STATUS with the new state
)
MASH_GAP_MS = 100  # between presses of the same button
MOTOR_START_MS = 600  # bench_quirks: from an OPEN press to the motor starting
BENCH_STATUS_DELAY_MS = (
    1100  # bench_quirks: from a press that moves nothing to its STATUS
)
CLOSE_IGNORED_AFTER_OPEN_MS = (
    300  # a real opener starting to open ignores a CLOSE this soon
)


class Opener:
    """A Security+ 2.0 opener on the other end of the line. It reacts to each door press it gets
        and reports the new state STATUS_DELAY_MS later. The door travels at SPEED and slows down in the
    last SOFT_STOP of a move, so a full move takes TRAVEL_MS.
        Without obstruction sensors it ignores CLOSE, which is why DoorControl sends a TOGGLE."""

    def __init__(
        self,
        door: Door,
        state: str,
        *,
        sensors: bool,
        status_delay_ms: int = STATUS_DELAY_MS,
        bench_quirks: bool = False,
    ) -> None:
        self.door = door
        self.status_delay_ms = status_delay_ms
        self.bench_quirks = bench_quirks
        self.starts_at: int | None = None
        self.report_as: str | None = None
        self.opened_at: int | None = None
        self.state = state
        self.sensors = sensors
        self.last_move = "CLOSING"
        self.reported = state
        self.report_at: int | None = None
        self.position = 0.0 if state == "CLOSED" else 1.0
        self.positions = [self.position]
        self.seen = door.mark()
        door.sp2_status(state)

    def quirk(self, action: int) -> bool:
        """The bench openers: the motor starts MOTOR_START_MS after an OPEN and sends MOTOR_ON, a
        STOP before then is answered with STOPPED and no MOTOR_ON, and a CLOSE at CLOSED with CLOSING and nothing after."""
        if not self.bench_quirks:
            return False
        if action == OPEN and self.state == "CLOSED" and self.starts_at is None:
            self.starts_at = self.door.now + MOTOR_START_MS
            self.opened_at = self.door.now
            return True
        if action == STOP and self.starts_at is not None:
            self.starts_at = None
            self.report_as = "STOPPED"
        elif action == CLOSE and self.sensors and self.state == "CLOSED":
            self.report_as = "CLOSING"
        else:
            return False
        self.report_at = self.door.now + BENCH_STATUS_DELAY_MS
        return True

    def press(self, action: int) -> None:
        if self.quirk(action):
            return
        moving = self.state in ("OPENING", "CLOSING")
        new = self.state
        just_opened = (
            self.opened_at is not None
            and self.door.now - self.opened_at < CLOSE_IGNORED_AFTER_OPEN_MS
        )
        if action == OPEN and self.state in ("CLOSED", "STOPPED", "CLOSING"):
            new = "OPENING"
            self.opened_at = self.door.now
        elif action == CLOSE and just_opened:
            pass
        elif action == CLOSE and self.sensors and self.state in ("OPEN", "STOPPED"):
            new = "CLOSING"
        elif action == STOP and moving:
            new = "STOPPED"
        elif action == TOGGLE:
            new = {
                "OPEN": "CLOSING",
                "CLOSED": "OPENING",
                "OPENING": "STOPPED",
                "CLOSING": "OPENING",
                "STOPPED": "OPENING" if self.last_move == "CLOSING" else "CLOSING",
            }[self.state]
        if new == self.state:
            return
        if self.report_at is not None and self.reported != self.state:
            # Every move is reported, however soon the next press changes it
            self.reported = self.state
            self.door.sp2_status(self.state)
        self.state = new
        if new in ("OPENING", "CLOSING"):
            self.last_move = new
        self.report_at = self.door.now + self.status_delay_ms

    def move(self, ms: int) -> None:
        """Moves the door for ms, slower in the soft stop; at the end it reports the limit."""
        opening = self.state == "OPENING"
        to_go = 1 - self.position if opening else self.position
        step = SPEED * ms / (3 if to_go <= SOFT_STOP else 1)
        if step >= to_go:
            self.position = 1.0 if opening else 0.0
            self.state = "OPEN" if opening else "CLOSED"
            self.report_at = self.door.now
        else:
            self.position += step if opening else -step
        self.positions.append(self.position)

    def run(self, ms: int) -> None:
        for _ in range(ms // 10):
            self.door.wait(10)
            mark = self.door.mark()
            for packet in self.door.transmits(self.seen, codes=False):
                if packet.startswith("DOOR_ACTION") and " byte1=1 " in packet:
                    self.press(press_nibble(packet))
                elif packet.startswith("GET_STATUS"):
                    self.reported = ""  # answered even when unchanged
                    self.report_at = self.door.now + self.status_delay_ms
            self.seen = mark
            now = self.door.now
            if self.starts_at is not None and now >= self.starts_at:
                self.starts_at = None
                self.state = self.last_move = "OPENING"
                self.report_at = now + self.status_delay_ms
                self.door.sp2_motor_on()
            if self.state in ("OPENING", "CLOSING") and self.starts_at is None:
                self.move(10)
            if self.report_at is not None and now >= self.report_at:
                self.report_at = None
                if self.report_as is not None:
                    self.reported, self.report_as = self.report_as, None
                    self.door.sp2_status(self.reported)
                elif self.reported != self.state:
                    self.reported = self.state
                    self.door.sp2_status(self.state)


FAR_GARAGE_MOTOR_START_MS = (
    2100  # from an OPEN press to MOTOR_ON and the motor starting
)


class FarGarageOpener(Opener):
    """The Far Garage opener on the bench. Its motor starts 2.1 s after an OPEN. A STOP before then
    leaves it STOPPED at the closed limit: it reports STOPPED, answers every status query with
    STOPPED until the next press, and opens fully on a CLOSE."""

    def __init__(self, door: Door, state: str, *, sensors: bool) -> None:
        super().__init__(door, state, sensors=sensors, bench_quirks=True)
        self.bottom_stopped = False

    def quirk(self, action: int) -> bool:
        if action == OPEN and self.position == 0.0 and self.starts_at is None:
            self.starts_at = self.door.now + FAR_GARAGE_MOTOR_START_MS
            self.bottom_stopped = False
            return True
        if action == STOP and self.starts_at is not None:
            self.starts_at = None
            self.state = self.report_as = "STOPPED"
            self.bottom_stopped = True
        elif action in (CLOSE, TOGGLE) and self.bottom_stopped:
            self.bottom_stopped = False
            self.state = self.last_move = "OPENING"
        else:
            return False
        self.report_at = self.door.now + BENCH_STATUS_DELAY_MS
        return True


def far_garage(sp2: Door, sensors: bool) -> tuple[FarGarageOpener, int]:
    sp2.durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)
    if sensors:
        sp2.obstruction_sensor()
    return FarGarageOpener(sp2, "CLOSED", sensors=sensors), sp2.mark()


def open_then_close(sp2: Door, opener: Opener) -> None:
    """The bench round: Open, Close 80 ms later, then 8 s to settle."""
    sp2.open()
    opener.run(80)
    sp2.close()
    opener.run(8000)


def test_rounds_of_open_then_close_from_closed_never_send_a_close(
    sp2: Door, sensors: bool
) -> None:
    """Far Garage C1R3: each Close goes out as a STOP before the motor starts, and the opener says
    STOPPED at the closed limit. The door never left CLOSED, so no Close follows: a CLOSE there
    opens this opener fully."""
    opener, m = far_garage(sp2, sensors)
    for _ in range(3):
        open_then_close(sp2, opener)
    assert presses(sp2, m) == [OPEN, STOP] * 3, sp2.trace(m)
    assert opener.position == 0.0
    assert sp2.state == "CLOSED"


def test_close_after_an_open_then_close_round_sends_nothing(
    sp2: Door, sensors: bool
) -> None:
    """Far Garage A80: after the round the opener answers every query STOPPED. A Close then sends
    nothing: the door never left CLOSED."""
    opener, m = far_garage(sp2, sensors)
    open_then_close(sp2, opener)
    sp2.close()
    opener.run(8000)
    assert presses(sp2, m) == [OPEN, STOP], sp2.trace(m)
    assert opener.position == 0.0
    assert sp2.state == "CLOSED"


def presses(door: Door, mark: int) -> list[int]:
    """The door presses sent, by DoorAction nibble. Each one's release must follow it with the
    same nibble and the next rolling code."""
    times = [e.t for e in door.since(mark, "tx")]
    assert all(b - a >= 150 for a, b in zip(times, times[1:], strict=False))
    sent = [t for t in door.transmits(mark) if t.startswith("DOOR_ACTION")]
    pressed = []
    for press, release in zip(sent[::2], sent[1::2], strict=True):
        assert " byte1=1 " in press
        nibble = press_nibble(press)
        code = int(press.rsplit("=", 1)[1])
        assert release == f"{release_packet(nibble)} code={code + 1}"
        pressed.append(nibble)
    return pressed


def mash(door: Door, opener: Opener, button: Callable[[], Door], times: int) -> None:
    for i in range(times):
        if i:
            opener.run(MASH_GAP_MS)
        button()


@pytest.fixture(params=[True, False], ids=["sensors_close", "no_sensors_toggle"])
def sensors(request: pytest.FixtureRequest) -> bool:
    return bool(request.param)


@pytest.fixture(params=[True, False], ids=["busy_line", "free_line"])
def busy(request: pytest.FixtureRequest) -> bool:
    return bool(request.param)


def setup_door(
    sp2: Door,
    state: str,
    *,
    sensors: bool,
    busy: bool,
    status_delay_ms: int = STATUS_DELAY_MS,
    bench_quirks: bool = False,
) -> tuple[Opener, int]:
    sp2.durations(TRAVEL_MS / 1000, TRAVEL_MS / 1000)
    if sensors:
        sp2.obstruction_sensor()
    opener = Opener(
        sp2,
        state,
        sensors=sensors,
        status_delay_ms=status_delay_ms,
        bench_quirks=bench_quirks,
    )
    sp2.line_busy(busy)
    return opener, sp2.mark()


def settle(sp2: Door, opener: Opener, *, busy: bool) -> None:
    if busy:
        opener.run(1000)
        sp2.line_busy(False)
    opener.run(TRAVEL_MS + 5000)


def close_nibble(sensors: bool) -> int:
    return CLOSE if sensors else TOGGLE


@pytest.mark.parametrize("times", [2, 3, 4])
def test_close_mashed_from_open_closes_once(
    sp2: Door, sensors: bool, busy: bool, times: int
) -> None:
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=busy)
    mash(sp2, opener, sp2.close, times)
    settle(sp2, opener, busy=busy)
    assert presses(sp2, m) == [close_nibble(sensors)]
    assert opener.state == "CLOSED"
    assert sp2.state == "CLOSED"


@pytest.mark.parametrize("times", [2, 3])
def test_open_mashed_from_closed_opens_once(
    sp2: Door, sensors: bool, busy: bool, times: int
) -> None:
    opener, m = setup_door(sp2, "CLOSED", sensors=sensors, busy=busy)
    mash(sp2, opener, sp2.open, times)
    settle(sp2, opener, busy=busy)
    assert presses(sp2, m) == [OPEN]
    assert opener.state == "OPEN"


def test_close_open_close_from_open_closes_once(sp2: Door, sensors: bool) -> None:
    """On a busy line each newer command replaces the one queued before it."""
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=True)
    sp2.close().open().close()
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == [close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_open_then_close_from_closed_sends_the_close(sp2: Door) -> None:
    """Open then Close from CLOSED leaves the door closed; with sensors the CLOSE goes out."""
    opener, m = setup_door(sp2, "CLOSED", sensors=True, busy=True)
    sp2.open().close()
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == [CLOSE]
    assert opener.state == "CLOSED"


def test_open_then_close_from_closed_without_sensors_sends_nothing(sp2: Door) -> None:
    """A close TOGGLE at CLOSED would open the door: nothing goes out."""
    opener, m = setup_door(sp2, "CLOSED", sensors=False, busy=True)
    sp2.open().close()
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == []
    assert opener.state == "CLOSED"


def test_close_mashed_while_closing_sends_nothing_more(
    sp2: Door, sensors: bool
) -> None:
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=False)
    sp2.close()
    opener.run(1000)
    assert opener.state == "CLOSING"
    sp2.line_busy()
    mash(sp2, opener, sp2.close, 3)
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == [close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_close_mashed_while_opening_stops_then_closes(
    sp2: Door, sensors: bool, busy: bool
) -> None:
    """A Close while opening stops the door, then closes it."""
    opener, m = setup_door(sp2, "CLOSED", sensors=sensors, busy=False)
    sp2.open()
    opener.run(1000)
    assert opener.state == "OPENING"
    m = sp2.mark()
    sp2.line_busy(busy)
    mash(sp2, opener, sp2.close, 3)
    settle(sp2, opener, busy=busy)
    assert presses(sp2, m) == [STOP, close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_stop_mashed_while_moving_stops_once(
    sp2: Door, sensors: bool, busy: bool
) -> None:
    opener, _ = setup_door(sp2, "CLOSED", sensors=sensors, busy=False)
    sp2.open()
    opener.run(1000)
    m = sp2.mark()
    sp2.line_busy(busy)
    mash(sp2, opener, sp2.stop, 3)
    settle(sp2, opener, busy=busy)
    assert presses(sp2, m) == [STOP]
    assert opener.state == "STOPPED"


@pytest.mark.parametrize(
    ("times", "sent", "end"), [(2, [], "OPEN"), (3, [TOGGLE], "CLOSED")]
)
def test_toggle_mashed_on_a_busy_line_nets_out(
    sp2: Door, sensors: bool, times: int, sent: list[int], end: str
) -> None:
    """Queued user toggles cancel in pairs: an even number sends nothing."""
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=True)
    for _ in range(times):
        sp2.toggle()
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == sent
    assert opener.state == end


@pytest.mark.parametrize("name", ["light", "lock"])
@pytest.mark.parametrize(("times", "wanted"), [(2, 0), (3, 1)])
def test_light_and_lock_toggle_mashed_on_a_busy_line_sends_the_last_state(
    sp2: Door, name: str, times: int, wanted: int
) -> None:
    """Off and unlocked: each toggle names the state it wants, so only the last one goes out."""
    sp2.sp2_status("CLOSED").line_busy()
    m = sp2.mark()
    for _ in range(times):
        getattr(sp2, name)("TOGGLE")
    sp2.free_line(2000)
    assert sp2.transmits(m, codes=False) == [
        f"{name.upper()} nibble={wanted} byte1=0 byte2=0"
    ]


@pytest.mark.parametrize("name", ["light", "lock"])
def test_light_and_lock_toggle_of_an_unknown_state_goes_out_as_toggles(
    sp2: Door, name: str
) -> None:
    """Before the first STATUS nothing names the state: every toggle goes out."""
    sp2.line_busy()
    m = sp2.mark()
    getattr(sp2, name)("TOGGLE")
    getattr(sp2, name)("TOGGLE")
    sp2.free_line(2000)
    assert (
        sp2.transmits(m, codes=False)
        == [f"{name.upper()} nibble=2 byte1=0 byte2=0"] * 2
    )


def test_close_mashed_while_its_release_waits_keeps_the_pair(
    sp2: Door, sensors: bool
) -> None:
    """A release delayed by a busy line still goes next."""
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=False)
    sp2.close()
    opener.run(50)
    sp2.line_busy()
    mash(sp2, opener, sp2.close, 3)
    settle(sp2, opener, busy=True)
    assert presses(sp2, m) == [close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_open_toggle_open_from_closed_opens_once(sp2: Door, sensors: bool) -> None:
    """A repeated Open still replaces the Toggle queued in between."""
    opener, m = setup_door(sp2, "CLOSED", sensors=sensors, busy=False)
    sp2.open()
    opener.run(50)
    sp2.toggle()
    opener.run(50)
    sp2.open()
    settle(sp2, opener, busy=False)
    assert presses(sp2, m) == [OPEN]
    assert opener.state == "OPEN"


def test_close_repeated_after_a_stale_status_closes_once(
    sp2: Door, sensors: bool
) -> None:
    """A STATUS from before the press does not end the repeat window."""
    opener, m = setup_door(sp2, "OPEN", sensors=sensors, busy=False)
    sp2.close()
    opener.run(50)
    sp2.sp2_status("OPEN")
    opener.run(50)
    sp2.close()
    settle(sp2, opener, busy=False)
    assert presses(sp2, m) == [close_nibble(sensors)]
    assert opener.state == "CLOSED"


@pytest.mark.parametrize(
    ("gap_ms", "status_delay_ms"), [(50, STATUS_DELAY_MS), (1000, 1500)]
)
def test_stop_right_after_an_open_stops_the_door(
    sp2: Door, sensors: bool, gap_ms: int, status_delay_ms: int
) -> None:
    """The Open went out but the door still reads CLOSED (no STATUS yet): the Stop is a STOP."""
    opener, m = setup_door(
        sp2, "CLOSED", sensors=sensors, busy=False, status_delay_ms=status_delay_ms
    )
    sp2.open()
    opener.run(gap_ms)
    sp2.stop()
    settle(sp2, opener, busy=False)
    assert presses(sp2, m) == [OPEN, STOP]
    assert opener.state == "STOPPED"
    assert sp2.logs("not moving", m) == []


def test_close_right_after_an_open_stops_then_closes(sp2: Door, sensors: bool) -> None:
    """A Close right after an Open sends a STOP, then the close once stopped."""
    opener, m = setup_door(sp2, "CLOSED", sensors=sensors, busy=False)
    sp2.open()
    opener.run(80)
    sp2.close()
    settle(sp2, opener, busy=False)
    assert presses(sp2, m) == [OPEN, STOP, close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_close_after_an_open_survives_a_stale_status(sp2: Door, sensors: bool) -> None:
    """A STATUS from before the Open does not cancel the close after the STOP."""
    opener, m = setup_door(sp2, "CLOSED", sensors=sensors, busy=False)
    sp2.open()
    opener.run(80)
    sp2.close()
    opener.run(20)
    sp2.sp2_status("CLOSED")
    assert len(sp2.logs("Report predates the press", m)) == 1
    settle(sp2, opener, busy=False)
    assert presses(sp2, m) == [OPEN, STOP, close_nibble(sensors)]
    assert opener.state == "CLOSED"


def test_open_then_close_before_the_motor_starts_sends_no_close(
    sp2: Door, sensors: bool
) -> None:
    """A STOP that beats the motor is answered STOPPED: the door stays CLOSED, twice over."""
    opener, _ = setup_door(
        sp2, "CLOSED", sensors=sensors, busy=False, bench_quirks=True
    )
    for _ in range(2):
        mark = sp2.mark()
        sp2.open()
        opener.run(80)
        sp2.close()
        opener.run(4000)
        assert presses(sp2, mark) == [OPEN, STOP]
        assert opener.state == "CLOSED"
        assert sp2.state == "CLOSED"


def test_press_counts_as_in_flight_only_until_the_answer_is_due(sp2: Door) -> None:
    """With no STATUS 2.5 s after the Open, the door reads as it was: a Stop finds it at rest."""
    opener, m = setup_door(
        sp2, "CLOSED", sensors=True, busy=False, status_delay_ms=5000
    )
    sp2.open()
    opener.run(2600)
    sp2.stop()
    assert len(sp2.logs("not moving", m)) == 1


def test_close_repeated_behind_the_stop_keeps_the_door_closed(sp2: Door) -> None:
    """Open, Close, Close with no sensors: the second Close keeps the wait for the STOP's answer,
    so no TOGGLE reopens a door the STOP kept closed."""
    opener, m = setup_door(sp2, "CLOSED", sensors=False, busy=False, bench_quirks=True)
    sp2.open()
    opener.run(80)
    sp2.close()
    opener.run(400)
    sp2.close()
    opener.run(5000)
    assert presses(sp2, m) == [OPEN, STOP]
    assert opener.state == sp2.state == "CLOSED"


def test_close_repeated_behind_the_stop_of_a_moving_door_closes_it(sp2: Door) -> None:
    """No sensors: Close while opening, then Close again before the STOPPED. The door closes."""
    opener, m = setup_door(sp2, "CLOSED", sensors=False, busy=False, bench_quirks=True)
    sp2.open()
    opener.run(1500)
    assert sp2.state == "OPENING"
    sp2.close()
    opener.run(100)
    sp2.close()
    opener.run(TRAVEL_MS + 5000)
    assert presses(sp2, m) == [OPEN, STOP, TOGGLE]
    assert opener.state == sp2.state == "CLOSED"


def test_closing_reported_for_a_close_at_closed_is_read_again(sp2: Door) -> None:
    """#298's CLOSE at CLOSED gets a lasting CLOSING; the status is read again (bench: unconfirmed)."""
    opener, _ = setup_door(sp2, "CLOSED", sensors=True, busy=False, bench_quirks=True)
    sp2.close()
    opener.run(1500)
    assert sp2.state == "CLOSING"
    opener.run(4500)
    assert sp2.state == "CLOSED"


def test_close_at_closed_after_a_closing_delay_is_read_again(sp2_delay: Door) -> None:
    """The read-back is timed from the CLOSE going out, not from the Close press."""
    sp2_delay.closing_delay(5)
    opener, m = setup_door(
        sp2_delay, "CLOSED", sensors=True, busy=False, bench_quirks=True
    )
    sp2_delay.close()
    opener.run(6500)
    assert sp2_delay.state == "CLOSING"
    opener.run(4500)
    assert sp2_delay.state == "CLOSED"


def test_close_at_closed_held_by_a_busy_line_is_read_again(sp2: Door) -> None:
    """The read-back is timed from the CLOSE going out, after 4.5 s on a busy line."""
    opener, m = setup_door(sp2, "CLOSED", sensors=True, busy=False, bench_quirks=True)
    sp2.line_busy()
    sp2.close()
    opener.run(4500)
    sp2.line_busy(False)
    opener.run(3000)
    assert sp2.state == "CLOSING"
    opener.run(2000)
    assert sp2.state == "CLOSED"


WIRE_FOR = {"open": {OPEN, STOP}, "close": {CLOSE, TOGGLE, STOP}, "stop": {STOP}}
LAST_WINS_SEQUENCES = [
    *itertools.product(["open", "close", "stop"], repeat=2),
    *itertools.product(["open", "close", "stop"], repeat=3),
    ("open", "close", "open", "close"),
    ("close", "open", "close", "open"),
    ("open", "stop", "close", "stop"),
    ("open", "close", "open", "close", "open"),
    ("close", "open", "close", "open", "close"),
    ("open", "close", "stop", "open", "close"),
]
LAST_WINS_GAPS_MS = [0, 80, 150, 300, 1000]
LAST_WINS_STARTS = ["CLOSED", "OPEN", "CLOSING"]


def last_wins_cases(last: str) -> list[tuple[tuple[str, ...], int, str]]:
    return [
        (sequence, gap_ms, start)
        for sequence in LAST_WINS_SEQUENCES
        if sequence[-1] == last
        for gap_ms in LAST_WINS_GAPS_MS
        for start in LAST_WINS_STARTS
    ]


def case_id(case: tuple[tuple[str, ...], int, str]) -> str:
    sequence, gap_ms, start = case
    return f"{'-'.join(sequence)}-{gap_ms}-{start}"


# After a Stop: the press already in flight starts the door, the STOP goes 150 ms behind its
# release and the opener answers it in about 1.1 s
STOP_TRAVEL_BOUND = 0.25
# Without obstruction sensors a Close is a TOGGLE, and a door stopped while closing reverses on
# it: it opens. ratgdo has no way to close it with one press (a follow-up)
TOGGLE_REVERSES = {
    "close-stop-close-1000-CLOSING",
    "close-stop-close-1000-OPEN",
    "close-stop-close-150-CLOSING",
    "close-stop-close-300-CLOSING",
    "close-stop-close-300-OPEN",
    "close-stop-close-80-CLOSING",
    "stop-close-1000-CLOSING",
    "stop-close-150-CLOSING",
    "stop-close-300-CLOSING",
    "stop-close-80-CLOSING",
    "stop-close-close-1000-CLOSING",
    "stop-close-close-150-CLOSING",
    "stop-close-close-300-CLOSING",
    "stop-close-close-80-CLOSING",
    "stop-open-close-150-CLOSING",
    "stop-open-close-80-CLOSING",
    "stop-stop-close-1000-CLOSING",
    "stop-stop-close-150-CLOSING",
    "stop-stop-close-300-CLOSING",
    "stop-stop-close-80-CLOSING",
}


def no_sensor_close_cases() -> list[object]:
    return [
        pytest.param(
            *case,
            id=case_id(case),
            marks=pytest.mark.xfail(
                case_id(case) in TOGGLE_REVERSES,
                reason="TOGGLE after a stop while closing opens the door",
                strict=True,
                raises=AssertionError,
            ),
        )
        for case in last_wins_cases("close")
    ]


class Mashed:
    """A sequence of door commands sent gap_ms apart to a simulated opener, then left to settle."""

    def __init__(
        self,
        sp2: Door,
        sensors: bool,
        start: str,
        gap_ms: int,
        sequence: tuple[str, ...],
    ) -> None:
        self.sp2 = sp2
        self.opener, self.mark = setup_door(
            sp2, start, sensors=sensors, busy=False, bench_quirks=True
        )
        self.issued: list[tuple[int, str]] = []
        for i, command in enumerate(sequence):
            if i:
                self.opener.run(gap_ms)
            self.issued.append((sp2.now, command))
            self.last_at = len(self.opener.positions) - 1
            self.last_t = sp2.now
            getattr(sp2, command)()
        self.opener.run(TRAVEL_MS + 8000)

    def check_wire(self) -> None:
        """A press on the wire serves the newest command at the time it goes out."""
        for event in self.sp2.since(self.mark, "tx"):
            if (
                not event.text.startswith("DOOR_ACTION")
                or " byte1=1 " not in event.text
            ):
                continue
            newest = [c for t, c in self.issued if t <= event.t][-1]
            assert press_nibble(event.text) in WIRE_FOR[newest], (event, newest)

    def check_stopped(self) -> None:
        """At rest, and after the Stop the door moved no more than a press in flight and its
        coast take; if it moved at all, a STOP went out after the Stop."""
        assert self.opener.state not in ("OPENING", "CLOSING")
        assert self.sp2.state == self.opener.state
        self.check_wire()
        after = self.opener.positions[self.last_at :]
        moved = max(abs(p - after[0]) for p in after)
        assert moved <= STOP_TRAVEL_BOUND, moved
        stops = [
            e
            for e in self.sp2.since(self.mark, "tx")
            if e.t >= self.last_t and e.text.startswith(press_packet(STOP))
        ]
        assert stops or moved == 0, self.sp2.trace(self.mark)

    def check_ends_at(self, state: str, target: float) -> None:
        """Ends at the target, reads as it is, and after the last command moves no more than a
        short partial move away from it."""
        assert self.opener.state == state
        assert self.sp2.state == state
        self.check_wire()
        after = self.opener.positions[self.last_at :]
        away = max(abs(p - target) for p in after) - abs(after[0] - target)
        assert away <= 0.1, away


@pytest.mark.parametrize(
    ("sequence", "gap_ms", "start"),
    last_wins_cases("open"),
    ids=[case_id(c) for c in last_wins_cases("open")],
)
def test_last_open_wins(
    sp2: Door, sensors: bool, start: str, gap_ms: int, sequence: tuple[str, ...]
) -> None:
    """Mashed door commands ending with an Open end open, by the shortest way there."""
    Mashed(sp2, sensors, start, gap_ms, sequence).check_ends_at("OPEN", 1.0)


@pytest.mark.parametrize(
    ("sequence", "gap_ms", "start"),
    last_wins_cases("close"),
    ids=[case_id(c) for c in last_wins_cases("close")],
)
def test_last_close_wins_with_sensors(
    sp2: Door, start: str, gap_ms: int, sequence: tuple[str, ...]
) -> None:
    Mashed(sp2, True, start, gap_ms, sequence).check_ends_at("CLOSED", 0.0)


@pytest.mark.parametrize(("sequence", "gap_ms", "start"), no_sensor_close_cases())
def test_last_close_wins_without_sensors(
    sp2: Door, start: str, gap_ms: int, sequence: tuple[str, ...]
) -> None:
    Mashed(sp2, False, start, gap_ms, sequence).check_ends_at("CLOSED", 0.0)


@pytest.mark.parametrize(
    ("sequence", "gap_ms", "start"),
    last_wins_cases("stop"),
    ids=[case_id(c) for c in last_wins_cases("stop")],
)
def test_last_stop_wins(
    sp2: Door, sensors: bool, start: str, gap_ms: int, sequence: tuple[str, ...]
) -> None:
    """Mashed door commands ending with a Stop leave the door at rest."""
    Mashed(sp2, sensors, start, gap_ms, sequence).check_stopped()


@pytest.mark.parametrize(
    ("start", "command", "end"),
    [
        pytest.param("CLOSED", "open", "OPEN", id="open"),
        pytest.param("OPEN", "close", "CLOSED", id="close"),
    ],
)
def test_no_per_command_age_out_moves_the_door_after_9_9_s_busy(
    sp2: Door, start: str, command: str, end: str
) -> None:
    """A stuck line flushes the whole queue and nothing ages out alone: the door still moves."""
    opener, _ = setup_door(sp2, start, sensors=True, busy=False)
    sp2.line_busy()
    getattr(sp2, command)()
    opener.run(9900)
    sp2.line_busy(False)
    opener.run(TRAVEL_MS + 5000)
    assert opener.state == sp2.state == end


@pytest.mark.parametrize(
    ("start", "command", "end"),
    [
        pytest.param("OPEN", "close", "CLOSED", id="toggle_while_closing_then_close"),
        pytest.param("CLOSED", "open", "OPEN", id="toggle_while_opening_then_open"),
    ],
)
def test_command_right_after_a_toggle_of_a_moving_door_goes_out(
    sp2: Door, start: str, command: str, end: str
) -> None:
    """A Toggle stops a moving door: until the opener answers, the way it goes is unknown, so the
    same command again still moves the door to where it asked."""
    opener, _ = setup_door(sp2, start, sensors=True, busy=False)
    getattr(sp2, command)()
    opener.run(1500)
    sp2.toggle()
    opener.run(300)
    getattr(sp2, command)()
    opener.run(TRAVEL_MS + 5000)
    assert opener.state == sp2.state == end


@pytest.fixture(params=["CLOSED", "OPEN"], ids=["after-opening", "after-closing"])
def half_way(request: pytest.FixtureRequest, sp2: Door) -> Opener:
    """Stopped half way after a move from either end, its durations known."""
    opener, _ = setup_door(sp2, request.param, sensors=True, busy=False)
    sp2.toggle()
    opener.run(TRAVEL_MS // 2)
    sp2.stop()
    opener.run(4000)
    assert opener.state == sp2.state == "STOPPED", sp2.trace()
    return opener


@pytest.mark.parametrize("gap", [50, 300])
@pytest.mark.parametrize(
    "command",
    [
        Door.open,
        Door.close,
        lambda door: door.position(0.9),
        lambda door: door.position(0.1),
    ],
    ids=["open", "close", "position-up", "position-down"],
)
@pytest.mark.parametrize("target", [0.46, 0.5, 0.54])
def test_position_move_to_where_the_door_still_is_ends_the_last_command(
    half_way: Opener, command, gap: int, target: float
) -> None:
    """Too near to move there, but the command's press is out and takes the door away."""
    sp2 = half_way.door
    command(sp2)
    half_way.run(gap)
    sp2.position(target)
    settle(sp2, half_way, busy=False)
    assert half_way.state == sp2.state == "STOPPED", sp2.trace()
    assert half_way.position == pytest.approx(target, abs=0.2), sp2.trace()
