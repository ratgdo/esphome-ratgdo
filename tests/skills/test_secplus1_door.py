"""Tests for the hardware-test skill's secplus1_door.py, with fake ratgdo and fake-opener clients."""

import argparse
import asyncio
import contextlib
import time
from types import SimpleNamespace
from unittest.mock import ANY

import _api
import pytest
import secplus1_door as door  # the path comes from conftest.py

REAL_SLEEP = asyncio.sleep


def log(text: str) -> SimpleNamespace:
    return SimpleNamespace(message=text.encode())


def ms() -> int:
    """The fake opener's clock."""
    return int(time.monotonic() * 1000)


class FakeOpener:
    """The fake opener's API: a set_status action, and log lines for what it hears on the line."""

    takes_status = True  # logs "status set to" for a set_status call

    def __init__(self, hears_queries=True, hears_toggle=True, panel=False):
        self.panel = panel  # a standard panel polls instead of ratgdo
        self.hears_queries = hears_queries
        self.hears_toggle = hears_toggle  # one toggle press arrives on the line
        self.statuses = []

    async def list_entities_services(self):
        return [], [SimpleNamespace(name="set_status", args=[])]

    async def execute_service(self, svc, values):
        self.statuses.append(values["door"])
        if self.takes_status:
            self.log_cb(
                log(f"[I][fake:058]: status set to 0x{values['door']:02X} at {ms()} ms")
            )
            self.answer(values["door"])

    def answer(self, status):
        """ratgdo's (or the panel's) next status query, answered."""
        if self.hears_queries:
            who = "panel" if self.panel else "rx"
            self.log_cb(log(f"[I][fake:064]: {who} 0x38 -> door 0x{status:02X}"))

    def subscribe_logs(self, cb, log_level=None):
        self.log_cb = cb
        self.answer(0x05)
        if self.hears_toggle:
            self.press()

    def press(self):
        """ratgdo sends a toggle press and the fake hears it."""
        self.ratgdo.sent_toggle()
        self.log_cb(log(f"[I][fake:070]: rx 0x30 at {ms()} ms"))

    async def disconnect(self):
        pass


class FakeRatgdo:
    def __init__(
        self, drop_on=None, actions=True, entities=("door", "log_level"), door=None
    ):
        self.drop_on = drop_on  # a cover command that makes the connection drop
        self.actions = (
            actions  # log a Door action line for each cover command (Verbose)
        )
        self.entities = entities
        self.door = door  # (position, operation) published at subscribe
        self.on_stop = None
        self.log_cb = None
        self.toggles = 0  # sent before the script reads the log
        self.sent = []

    async def list_entities_services(self):
        ents = [
            SimpleNamespace(object_id=n, key=i) for i, n in enumerate(self.entities)
        ]
        return ents, []

    def sent_toggle(self):
        if self.log_cb is None:
            self.toggles += 1
        else:
            self.log_cb(log("[D][ratgdo_secplus1:103]: Sent byte: [30]"))

    def subscribe_logs(self, cb, log_level=None):
        self.log_cb = cb
        for _ in range(self.toggles):
            self.sent_toggle()
        for line in getattr(self, "logs", []):
            cb(log(line))

    def subscribe_states(self, cb):
        self.state_cb = cb
        if "log_level" in self.entities:
            cb(SimpleNamespace(key=1, state=getattr(self, "level", "Normal")))
        if self.door is not None:
            position, operation = self.door
            cb(
                SimpleNamespace(
                    key=0,
                    position=position,
                    current_operation=SimpleNamespace(name=operation),
                )
            )

    def select_command(self, key, value):
        self.sent.append(f"select {value}")
        if not getattr(self, "ignores_select", False):
            self.state_cb(SimpleNamespace(key=1, state=value))

    def cover_command(self, key, position=None, stop=False):
        verb = "stop" if stop else ("open" if position else "close")
        self.sent.append(verb)
        if self.actions:
            self.log_cb(log(f"[D][ratgdo_secplus1:035]: Door action: {verb.upper()}"))
        # Lines that arrive in one burst after this command
        for line in getattr(self, "logs_after", {}).get(verb, []):
            self.log_cb(log(line))
        if verb == self.drop_on:
            asyncio.ensure_future(self.on_stop(False))

    async def disconnect(self):
        pass


@pytest.fixture(autouse=True)
def no_waits(monkeypatch):
    async def fast_sleep(seconds):
        # Loop turns in proportion, so a travel started by a toggle finishes before the final check
        for _ in range(5 + 5 * int(seconds)):
            await REAL_SLEEP(0)

    monkeypatch.setattr(door.asyncio, "sleep", fast_sleep)
    monkeypatch.setattr(door, "APPLY_WAIT", 0.05)
    monkeypatch.setattr(door, "START_WAIT", 0.05)
    # The fakes stamp real time, and a busy machine can stall a test for over a second
    monkeypatch.setattr(door, "LATE", 60)


REAL_SCENARIOS = dict(door.SCENARIOS)


@pytest.fixture(autouse=True)
def any_result(monkeypatch):
    """The one-toggle fakes here prove the run's own checks; test_expected_* checks the results."""
    scenarios = {
        name: row._replace(expected=ANY) for name, row in door.SCENARIOS.items()
    }
    monkeypatch.setattr(door, "SCENARIOS", scenarios)


def run(monkeypatch, scenario, opener, ratgdo, lines=None):
    opener.ratgdo = ratgdo

    async def fake_connect(host, key, timeout=60, on_stop=None):
        client = opener if host == "fake" else ratgdo
        client.on_stop = on_stop
        return client

    monkeypatch.setattr(door, "connect", fake_connect)
    lines = [] if lines is None else lines
    args = argparse.Namespace(
        ratgdo="ratgdo", fake="fake", scenario=scenario, key=None, fake_key=None
    )
    with _api.end_line(lines.append):
        asyncio.run(door.run(args, lines.append))
    return lines


@pytest.mark.parametrize(
    ("state", "last_dir", "model", "expected"),
    [
        ("CLOSED", "OPENING", "stop", "OPENING"),
        ("OPEN", "OPENING", "stop", "CLOSING"),
        ("OPENING", "OPENING", "stop", "STOPPED"),
        ("CLOSING", "CLOSING", "stop", "STOPPED"),
        ("CLOSING", "CLOSING", "reverse", "OPENING"),
        ("STOPPED", "OPENING", "stop", "CLOSING"),
        ("STOPPED", "CLOSING", "stop", "OPENING"),
    ],
)
def test_toggle_moves_the_model_door(state, last_dir, model, expected):
    assert door.next_state(state, last_dir, model) == expected


def test_live_line_ends_cleanly(monkeypatch):
    ratgdo = FakeRatgdo(
        door=(0.0, "IDLE")
    )  # the toggle closes the fake door from STOPPED
    lines = run(monkeypatch, "open_from_stopped", FakeOpener(), ratgdo)
    assert lines[-1].startswith("END fake door=")
    assert ratgdo.sent == ["select Verbose", "open", "select Normal"]


def test_a_stopped_start_reports_the_move_up_first(monkeypatch):
    """ratgdo has to know that the door last moved up: the first toggle then closes it."""
    opener = FakeOpener()
    run(monkeypatch, "open_from_stopped", opener, FakeRatgdo(door=(0.0, "IDLE")))
    assert opener.statuses[:2] == [door.CODES["OPENING"], door.CODES["STOPPED"]]


def test_an_end_start_reports_only_the_end(monkeypatch):
    opener = FakeOpener(hears_toggle=False)
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_close_from_ends", opener, FakeRatgdo())
    assert opener.statuses == [door.CODES["CLOSED"]]


def test_dead_line_is_incomplete(monkeypatch):
    with pytest.raises(SystemExit) as exit_:
        run(
            monkeypatch,
            "open_from_stopped",
            FakeOpener(hears_queries=False),
            FakeRatgdo(),
        )
    assert exit_.value.code == 1


@pytest.mark.parametrize(
    ("who", "line", "counts"),
    [
        ("ratgdo", "Sent byte: [30]", "2: ratgdo logged 30, the fake heard none"),
        ("ratgdo", "Sent byte: [31]", "2: ratgdo logged 31, the fake heard none"),
        ("fake", "rx 0x30 at 5 ms", "2: ratgdo logged none, the fake heard 30"),
    ],
    ids=["a lost press", "a lost release", "noise read as a press"],
)
def test_a_garbled_press_is_incomplete(monkeypatch, who, line, counts):
    opener, ratgdo = FakeOpener(), FakeRatgdo(door=(0.0, "IDLE"))
    press = opener.press
    if who == "ratgdo":
        ratgdo.logs = [f"[D][x:1]: {line}"]
    else:
        opener.press = lambda: (press(), opener.log_cb(log(f"[I][x:1]: {line}")))
    lines = []
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_from_stopped", opener, ratgdo, lines)
    assert lines[-1].startswith("END incomplete") and counts in lines[-1]


@pytest.mark.parametrize(
    ("sent", "heard", "difference"),
    [
        (["30", "31"], ["30", "31"], ""),
        # one press lost and one made of noise: the counts agree
        (
            ["30", "31", "30"],
            ["30", "30", "31"],
            "2: ratgdo logged 31, the fake heard 30",
        ),
        ([], ["30"], "1: ratgdo logged none, the fake heard 30"),
    ],
)
def test_the_first_difference_is_named(sent, heard, difference):
    found = door.first_difference(sent, heard)
    assert found.endswith(difference) and bool(found) == bool(difference)


@pytest.mark.parametrize("byte", ["FF", "36", "37"])
def test_other_bytes_are_counted_but_do_not_void_the_run(monkeypatch, byte):
    opener = FakeOpener()
    press = opener.press
    opener.press = lambda: (
        press(),
        opener.log_cb(log(f"[I][fake:1]: rx 0x{byte} at 5 ms")),
    )
    ratgdo = FakeRatgdo(door=(0.0, "IDLE"))
    lines = run(monkeypatch, "open_from_stopped", opener, ratgdo)
    assert "1 unknown bytes" in lines[-1]


def test_dropped_connection_is_incomplete(monkeypatch):
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, "open_from_stopped", FakeOpener(), FakeRatgdo(drop_on="open"))
    assert exit_.value.code == 1


def test_log_level_restored_when_the_run_fails(monkeypatch):
    ratgdo = FakeRatgdo(drop_on="open")
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_from_stopped", FakeOpener(), ratgdo)
    assert ratgdo.sent[-1] == "select Normal"


@pytest.mark.parametrize(
    ("scenario", "ratgdo"),
    [
        ("open_from_stopped", FakeRatgdo(actions=False)),  # no Verbose lines
        ("open_from_stopped", FakeRatgdo(entities=("door",))),  # no Log level select
        ("open_close_from_ends", FakeRatgdo()),  # ratgdo never shows the fake's CLOSED
    ],
)
def test_unproven_run_is_incomplete(monkeypatch, scenario, ratgdo):
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, scenario, FakeOpener(), ratgdo)
    assert exit_.value.code == 1


def test_ratgdo_showing_the_fakes_end_passes(monkeypatch):
    lines = run(
        monkeypatch,
        "open_close_from_ends",
        FakeOpener(),  # its one toggle opens the fake door from CLOSED
        FakeRatgdo(door=(1.0, "IDLE")),
    )
    assert lines[-1].startswith("END fake door=OPEN")


@pytest.mark.parametrize(
    ("opener", "ratgdo"),
    [
        (FakeOpener(hears_toggle=False), FakeRatgdo()),  # no toggle reached the fake
        (
            FakeOpener(hears_toggle=False),
            FakeRatgdo(door=(1.0, "IDLE")),
        ),  # fake STOPPED, ratgdo OPEN
    ],
)
def test_no_toggle_or_wrong_stopped_state_is_incomplete(monkeypatch, opener, ratgdo):
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, "open_from_stopped", opener, ratgdo)
    assert exit_.value.code == 1


def test_fewer_action_lines_than_commands_is_incomplete(monkeypatch):
    ratgdo = FakeRatgdo(door=(1.0, "IDLE"))
    ratgdo.actions = False
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_close_from_ends", FakeOpener(), ratgdo)


def test_stopped_at_an_end_position_passes_with_the_decoded_state(monkeypatch):
    """STOPPED keeps the last position (here 0); the decoded state in the log proves it."""
    ratgdo = FakeRatgdo(door=(0.0, "IDLE"))
    ratgdo.logs = ["[D][ratgdo:122]: Door state=STOPPED"]
    lines = run(monkeypatch, "open_from_stopped_no_reply", FakeOpener(), ratgdo)
    assert lines[-1].startswith("END fake door=STOPPED")


@pytest.mark.parametrize(
    ("before", "last", "passes"),
    [
        (
            "STOPPED",
            "STOPPED",
            True,
        ),  # CLOSING was read once and never became the state
        (
            "CLOSING",
            "STOPPED",
            False,
        ),  # STOPPED was read once and never became the state
        ("STOPPED", "CLOSING", False),
    ],
)
def test_a_state_read_only_once(monkeypatch, before, last, passes):
    """ratgdo logs "Door state=" on a change alone, so back at STOPPED it logs only what it read."""
    ratgdo = FakeRatgdo(door=(0.0, "IDLE"))
    ratgdo.logs_after = {
        "open": [
            f"[D][ratgdo_secplus1:068]: Door action: OPEN, door state: {before}",
            f"[D][ratgdo_secplus1:208]: Door maybe {last}, awaiting confirm",
        ]
    }
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "open_from_stopped_no_reply", FakeOpener(), ratgdo, lines)
    assert lines[-1].startswith("END fake door=STOPPED") == passes, lines[-1]


def test_stopped_without_the_decoded_state_is_incomplete(monkeypatch):
    with pytest.raises(SystemExit):
        run(
            monkeypatch,
            "open_from_stopped_no_reply",
            FakeOpener(),
            FakeRatgdo(door=(0.0, "IDLE")),
        )


def test_an_earlier_stopped_does_not_prove_a_later_state(monkeypatch):
    """The last decoded state counts: STOPPED then OPEN does not prove a STOPPED fake."""
    ratgdo = FakeRatgdo(door=(1.0, "IDLE"))
    ratgdo.logs = [
        "[D][ratgdo:122]: Door state=STOPPED",
        "[D][ratgdo:122]: Door state=OPEN",
    ]
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_from_stopped_no_reply", FakeOpener(), ratgdo)


def test_fake_door_still_moving_at_the_end_is_incomplete(monkeypatch):
    """A travel that has not finished leaves no end state to compare, so the run cannot pass."""

    async def stalled_travel(seconds):
        await REAL_SLEEP(10 if seconds == door.TRAVEL else 0)

    monkeypatch.setattr(door.asyncio, "sleep", stalled_travel)
    ratgdo, lines = FakeRatgdo(door=(1.0, "IDLE")), []
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_close_from_ends", FakeOpener(), ratgdo, lines)
    assert "the fake door is still" in lines[-1]


@pytest.mark.parametrize(
    ("at", "expected"),
    [
        (3, ("time", 3, 0.0)),
        ("T2+0.3", ("toggle", 2, 0.3)),
        ("DCLOSING+0.1", ("state", "CLOSING", 0.1)),
    ],
)
def test_command_delays(at, expected):
    assert door.parse_trigger(at) == expected


@pytest.mark.parametrize("at", ["X1+0.2", "DSIDEWAYS+1", "T+1"])
def test_bad_command_delay_stops_the_run(at):
    with pytest.raises(SystemExit):
        door.parse_trigger(at)


def test_every_scenario_delay_parses():
    for scenario in door.SCENARIOS.values():
        for at, _ in scenario.commands:
            door.parse_trigger(at)


class FakeRatgdoOneCommandTwice(FakeRatgdo):
    """Logs two Door action lines for the first command and none for the second."""

    def cover_command(self, key, position=None, stop=False):
        self.commands = getattr(self, "commands", 0) + 1
        first = self.commands == 1
        self.actions = first
        super().cover_command(key, position=position, stop=stop)
        if first:
            self.log_cb(log("[D][ratgdo_secplus1:035]: Door action: STOP"))


def test_an_extra_action_line_does_not_stand_in_for_an_ignored_command(monkeypatch):
    ratgdo = FakeRatgdoOneCommandTwice(door=(1.0, "IDLE"))
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_close_from_ends", FakeOpener(), ratgdo)


class FakeRatgdoWrongVerb(FakeRatgdo):
    """Answers the Close with an OPEN line, as if a firmware retry stood in for it."""

    def cover_command(self, key, position=None, stop=False):
        if position == 0.0:
            self.sent.append("close")
            self.log_cb(log("[D][ratgdo_secplus1:035]: Door action: OPEN"))
            return
        super().cover_command(key, position=position, stop=stop)


@pytest.mark.parametrize(
    ("ratgdo", "passes"),
    [
        (FakeRatgdo(door=(1.0, "IDLE")), True),
        (FakeRatgdoWrongVerb(door=(1.0, "IDLE")), False),
    ],
)
def test_the_first_action_line_must_name_the_command(monkeypatch, ratgdo, passes):
    if passes:
        run(monkeypatch, "open_close_from_ends", FakeOpener(), ratgdo)
    else:
        with pytest.raises(SystemExit):
            run(monkeypatch, "open_close_from_ends", FakeOpener(), ratgdo)


class FakeRatgdoStopsFirst(FakeRatgdo):
    """Logs the decoded state after the Open, and answers the Close with a STOP."""

    def __init__(self, decoded_after_open, **kwargs):
        super().__init__(**kwargs)
        self.decoded_after_open = decoded_after_open

    def cover_command(self, key, position=None, stop=False):
        if position == 0.0:
            self.sent.append("close")
            self.log_cb(log("[D][ratgdo_secplus1:035]: Door action: STOP"))
            return
        super().cover_command(key, position=position, stop=stop)
        self.log_cb(log(f"[D][ratgdo:126]: Door state={self.decoded_after_open}"))


@pytest.mark.parametrize(
    ("decoded", "stop_first", "end"),
    [
        ("OPENING", None, "END fake door="),
        ("OPEN", None, "END incomplete"),
        ("OPEN", 1, "END fake door="),
    ],
)
def test_a_stop_answers_a_close_only_where_expected(
    monkeypatch, decoded, stop_first, end
):
    """Close while ratgdo reads OPENING stops the door first. At OPEN a STOP is not its answer, unless
    the scenario says so."""
    scenario = door.SCENARIOS["close_while_opening"]._replace(stop_first=stop_first)
    monkeypatch.setitem(door.SCENARIOS, "close_while_opening", scenario)
    ratgdo = FakeRatgdoStopsFirst(decoded, door=(1.0, "IDLE"))
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "close_while_opening", FakeOpener(), ratgdo, lines)
    assert lines[-1].startswith(end), "\n".join(lines)


class FakeOpenerPanelMode(FakeOpener):
    """The fake left in 0x37 panel mode: it logs status queries it did not answer."""

    def subscribe_logs(self, cb, log_level=None):
        super().subscribe_logs(cb, log_level)
        cb(log("[I][fake:070]: rx 0x38 unanswered (0x37 panel)"))


def test_unanswered_status_queries_make_the_run_incomplete(monkeypatch):
    with pytest.raises(SystemExit):
        run(
            monkeypatch,
            "open_from_stopped",
            FakeOpenerPanelMode(),
            FakeRatgdo(door=(0.0, "IDLE")),
        )


class FakeRatgdoAtDebug(FakeRatgdo):
    """A board the operator left at Debug."""

    level = "Debug"


def test_the_log_level_is_set_back_to_what_it_was(monkeypatch):
    ratgdo = FakeRatgdoAtDebug(door=(0.0, "IDLE"))
    run(monkeypatch, "open_from_stopped", FakeOpener(), ratgdo)
    assert ratgdo.sent[0] == "select Verbose"
    assert ratgdo.sent[-1] == "select Debug"


class FakeRatgdoNoLevelState(FakeRatgdo):
    """A build whose Log level select never reports its state."""

    def subscribe_states(self, cb):
        self.state_cb = cb
        if self.door is not None:
            position, operation = self.door
            cb(
                SimpleNamespace(
                    key=0,
                    position=position,
                    current_operation=SimpleNamespace(name=operation),
                )
            )


def test_no_log_level_state_stops_before_changing_anything(monkeypatch):
    monkeypatch.setattr(door, "LEVEL_WAIT", 0.05)
    ratgdo = FakeRatgdoNoLevelState(door=(0.0, "IDLE"))
    with pytest.raises(SystemExit, match="never arrived"):
        run(monkeypatch, "open_from_stopped", FakeOpener(), ratgdo)
    assert ratgdo.sent == []


def test_a_restore_that_does_not_take_is_named(monkeypatch):
    """The board keeps Verbose after the restore: the warning names the level it should have had."""
    monkeypatch.setattr(door, "LEVEL_WAIT", 0.05)
    ratgdo = FakeRatgdoAtDebug(door=(0.0, "IDLE"))
    original = ratgdo.select_command

    def select(key, value):
        ratgdo.ignores_select = value != "Verbose"
        original(key, value)

    ratgdo.select_command = select
    lines = run(monkeypatch, "open_from_stopped", FakeOpener(), ratgdo)
    assert any("not Debug as before the run" in line for line in lines)


def test_a_state_window_missed_in_a_log_burst_is_reported_not_sent(monkeypatch):
    """A burst of late log lines can carry CLOSING in and out before the trigger checks. The Close
    must not go out against STOPPED, which tests a different path: the run is incomplete, and says
    why instead of waiting 30 s."""
    ratgdo = FakeRatgdo(door=(1.0, "IDLE"))
    ratgdo.logs_after = {
        "open": [
            "[D][ratgdo:122]: Door state=CLOSING",
            "[D][ratgdo:122]: Door state=STOPPED",
        ]
    }
    scenario = door.SCENARIOS["open_from_stopped"]._replace(
        commands=[(3, "open"), ("DCLOSING+0.1", "close")]
    )
    monkeypatch.setitem(door.SCENARIOS, "window", scenario)
    lines = []
    with pytest.raises(SystemExit):
        run(monkeypatch, "window", FakeOpener(), ratgdo, lines)
    assert [c for c in ratgdo.sent if not c.startswith("select")] == ["open"], (
        ratgdo.sent
    )
    assert any("close not sent" in line and "now STOPPED" in line for line in lines), (
        "\n".join(lines)
    )


def test_status_from_a_standard_panel_counts_as_answered(monkeypatch):
    """With the fake's standard panel on, ratgdo does not emulate and sends no 0x38 itself; the
    panel's answered polls, with ratgdo decoding a door state, show the status line works."""
    ratgdo = FakeRatgdo(door=(1.0, "IDLE"))
    ratgdo.logs = ["[D][ratgdo:122]: Door state=CLOSED"]
    lines = run(monkeypatch, "open_close_from_ends", FakeOpener(panel=True), ratgdo)
    assert lines[-1].startswith("END "), lines[-1]


def test_panel_answers_ratgdo_never_decoded_fail_the_run(monkeypatch):
    """The fake logs a panel answer as it sends it, so with the fake-to-ratgdo direction dead the
    answers still log; ratgdo decoding no door state must fail the run."""
    ratgdo = FakeRatgdo(door=(1.0, "IDLE"))
    lines = []
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_close_from_ends", FakeOpener(panel=True), ratgdo, lines)
    assert any("ratgdo decoded no door state" in line for line in lines), "\n".join(
        lines
    )


class FakeOpenerHearsToggles(FakeOpener):
    """Hears no toggle by itself; the ratgdo fake below presses them."""

    def __init__(self):
        super().__init__(hears_toggle=False)


class FakeRatgdoToggles(FakeRatgdo):
    """Presses the toggles a build sends for each command, once, and shows the end it reaches."""

    def __init__(self, opener, presses, **kwargs):
        super().__init__(**kwargs)
        self.opener, self.presses = opener, dict(presses)

    def cover_command(self, key, position=None, stop=False):
        super().cover_command(key, position=position, stop=stop)
        for _ in range(self.presses[self.sent[-1]]):
            self.opener.press()


@pytest.mark.parametrize(
    ("scenario", "presses", "shown", "end"),
    [
        ("open_from_stopped", {"open": 3}, (1.0, "IDLE"), "END fake door=OPEN"),
        # both builds would send this one toggle: comparing them alone passes
        (
            "open_from_stopped",
            {"open": 1},
            (0.0, "IDLE"),
            "END FAIL: 1 toggles and the door CLOSED",
        ),
    ],
)
def test_expected_toggles_and_end_state(monkeypatch, scenario, presses, shown, end):
    monkeypatch.setattr(door, "SCENARIOS", REAL_SCENARIOS)
    opener = FakeOpenerHearsToggles()
    ratgdo = FakeRatgdoToggles(opener, presses, door=shown)
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, scenario, opener, ratgdo, lines)
    assert lines[-1].startswith(end), "\n".join(lines)


@pytest.mark.parametrize(
    ("answer", "end"), [("STOP", "END fake door=CLOSED"), ("CLOSE", "END incomplete")]
)
def test_a_close_behind_the_opens_second_toggle_is_answered_with_a_stop(
    monkeypatch, answer, end
):
    """A CLOSE there means ratgdo had read STOPPED already: as many toggles, but another case."""
    monkeypatch.setattr(door, "SCENARIOS", REAL_SCENARIOS)
    opener = FakeOpenerHearsToggles()
    ratgdo = FakeRatgdoToggles(
        opener, {"open": 2, "close": 3}, actions=False, door=(0.0, "IDLE")
    )
    ratgdo.logs_after = {
        "open": ["[D][ratgdo_secplus1:035]: Door action: OPEN"],
        "close": [f"[D][ratgdo_secplus1:035]: Door action: {answer}"],
    }
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "open_then_close_while_closing", opener, ratgdo, lines)
    assert lines[-1].startswith(end), "\n".join(lines)


DROPS = "[D][ratgdo_secplus1:070]: Dropping the rest of the previous toggle sequence"


@pytest.mark.parametrize(
    ("answer", "end"),
    [
        ([DROPS], "END fake door=CLOSED"),
        ([], "END incomplete"),
        ([DROPS, "[D][ratgdo_secplus1:035]: Door action: STOP"], "END incomplete"),
    ],
    ids=["dropped", "no_line", "stopped"],
)
def test_a_close_behind_the_opens_first_toggle_needs_no_toggle(
    monkeypatch, answer, end
):
    """That toggle sends the door down, as the Close wants."""
    monkeypatch.setattr(door, "SCENARIOS", REAL_SCENARIOS)
    opener = FakeOpenerHearsToggles()
    ratgdo = FakeRatgdoToggles(
        opener, {"open": 1, "close": 0}, actions=False, door=(0.0, "IDLE")
    )
    ratgdo.logs_after = {
        "open": ["[D][ratgdo_secplus1:035]: Door action: OPEN"],
        "close": answer,
    }
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "open_then_close_before_closing", opener, ratgdo, lines)
    assert lines[-1].startswith(end), "\n".join(lines)


def test_a_close_after_the_first_closing_read_is_another_case(monkeypatch):
    opener = FakeOpenerHearsToggles()
    ratgdo = FakeRatgdoToggles(
        opener, {"open": 1, "close": 0}, actions=False, door=(0.0, "IDLE")
    )
    ratgdo.logs_after = {
        "open": [
            "[D][ratgdo_secplus1:035]: Door action: OPEN",
            "[D][ratgdo_secplus1:208]: Door maybe CLOSING, awaiting confirm",
        ],
        "close": [DROPS],
    }
    lines = []
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_then_close_before_closing", opener, ratgdo, lines)
    assert "had already read CLOSING" in lines[-1]


def test_a_state_the_fake_never_took_is_incomplete(monkeypatch):
    opener = FakeOpener()
    opener.takes_status = False
    lines = []
    with pytest.raises(SystemExit):
        run(monkeypatch, "open_from_stopped", opener, FakeRatgdo(), lines)
    assert "never logged that it took OPENING" in lines[-1]


class FakeOpenerLateStatus(FakeOpener):
    """Takes each status but STOPPED some time after the call, as over a slow Wi-Fi link."""

    async def execute_service(self, svc, values):
        if values["door"] != door.CODES["STOPPED"]:
            time.sleep(0.03)
        await super().execute_service(svc, values)


def test_a_state_taken_too_late_is_incomplete(monkeypatch):
    monkeypatch.setattr(door, "LATE", 0.02)
    lines = []
    with pytest.raises(SystemExit):
        run(
            monkeypatch,
            "open_from_stopped",
            FakeOpenerLateStatus(),
            FakeRatgdo(door=(0.0, "IDLE")),
            lines,
        )
    assert any("too close to ratgdo's 2 s wait" in line for line in lines)


@pytest.mark.parametrize(("before", "passes"), [("STOPPED", True), ("UNKNOWN", False)])
def test_a_door_action_line_alone_proves_an_unchanged_state(
    monkeypatch, before, passes
):
    """Stopped since before the run: ratgdo logs no "Door state=" and no "Door maybe"."""
    ratgdo = FakeRatgdo(door=(0.0, "IDLE"))
    ratgdo.logs_after = {
        "open": [f"[D][ratgdo_secplus1:068]: Door action: OPEN, door state: {before}"]
    }
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "open_from_stopped_no_reply", FakeOpener(), ratgdo, lines)
    assert lines[-1].startswith("END fake door=STOPPED") == passes, lines[-1]


def test_an_end_state_the_fake_has_not_taken_is_incomplete(monkeypatch):
    """A report still waiting at the end is cancelled, so its own problem would never show."""

    class SlowOpener(FakeOpener):
        async def execute_service(self, svc, values):
            self.takes_status = not self.statuses
            await super().execute_service(svc, values)

    monkeypatch.setattr(door, "APPLY_WAIT", 60)
    lines = []
    with pytest.raises(SystemExit):
        run(
            monkeypatch,
            "open_close_from_ends",
            SlowOpener(),
            FakeRatgdo(door=(1.0, "IDLE")),
            lines,
        )
    assert "had not taken" in lines[-1]


def test_a_door_action_line_behind_the_toggle_still_counts_for_its_command(monkeypatch):
    """The fake's "rx 0x30" line can reach the script before ratgdo's own line for that command."""

    class LateLines(FakeRatgdo):
        def cover_command(self, key, position=None, stop=False):
            self.actions = False
            super().cover_command(key, position, stop)
            line = f"[D][ratgdo_secplus1:035]: Door action: {self.sent[-1].upper()}"
            loop = asyncio.get_running_loop()
            loop.call_later(0.02, lambda: self.log_cb(log(line)))

    scenario = door.SCENARIOS["open_then_close_before_closing"]
    monkeypatch.setitem(
        door.SCENARIOS,
        "late_line",
        scenario._replace(before_read=None, no_toggle=None),
    )

    async def fast_sleep(seconds):
        await REAL_SLEEP(0.05 if seconds > door.TRAVEL else 0)

    monkeypatch.setattr(door.asyncio, "sleep", fast_sleep)
    lines = []
    with contextlib.suppress(SystemExit):
        run(monkeypatch, "late_line", FakeOpener(), LateLines(), lines)
    assert "no Door action line" not in lines[-1]
    assert "the first Door action after" not in lines[-1]
