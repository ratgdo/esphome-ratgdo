"""Tests for the hardware-test skill's drive.py, with a fake API client (no device needed)."""

import argparse
import asyncio
import contextlib
from types import SimpleNamespace

import drive  # the path comes from conftest.py
import pytest

# drive.asyncio is the asyncio module, so the fixture patches it for everyone
REAL_SLEEP = asyncio.sleep
ENTITIES = ["door", "encoder", "toggle_door", "restart", "log_level", "encoder_reverse"]


class FakeClient:
    """Records every command; the steps action can be told to fail."""

    def __init__(
        self,
        entities=ENTITIES,
        steps_fail=False,
        steps_counted=1.0,
        moves=True,
        start=0.0,
    ):
        self.entities = [
            SimpleNamespace(
                object_id=name,
                key=i,
                options=["Normal", "Verbose"] if name == "log_level" else [],
            )
            for i, name in enumerate(entities)
        ]
        self.services = [SimpleNamespace(name="steps", args=[])]
        self.steps_fail = steps_fail
        self.steps_counted = (
            steps_counted  # share of sent steps the fake encoder counts
        )
        self.encoder = -117.0
        self.on_state = None
        self.sent = []
        self.after_stop = []  # door operation to report after each Stop, in order (default IDLE)
        self.moves = moves  # the door answers open/close/position commands
        self.start = (
            start  # door position reported at subscribe; None reports no door state
        )

    async def list_entities_services(self):
        return self.entities, self.services

    def subscribe_states(self, cb):
        self.on_state = cb
        idle = SimpleNamespace(name="IDLE")
        if self.start is not None:
            cb(SimpleNamespace(key=0, position=self.start, current_operation=idle))
        cb(SimpleNamespace(key=1, state=self.encoder))

    def subscribe_logs(self, cb, log_level=None):
        self.log_cb = cb
        # The firmware logs its decoded state; at an end it says so (STOPPED can sit at 0 or 1 too)
        decoded = getattr(self, "decoded", {1.0: "OPEN", 0.0: "CLOSED"}.get(self.start))
        if decoded:
            cb(
                SimpleNamespace(
                    message=f"[D][ratgdo:122]: Door state={decoded}".encode()
                )
            )

    def cover_command(self, key, position=None, stop=False):
        self.sent.append("stop" if stop else f"position {position}")
        if getattr(self, "logs_actions", False):
            self.log_cb(
                SimpleNamespace(
                    message=f"[D][ratgdo_dry_contact:082]: Door action: {self.next_action_verb()}".encode()
                )
            )
        if not stop and self.moves:
            name = "IS_OPENING" if position > self.start else "IS_CLOSING"
            self.on_state(
                SimpleNamespace(
                    key=0,
                    position=self.start,
                    current_operation=SimpleNamespace(name=name),
                )
            )
        if stop:
            operation = SimpleNamespace(
                name=self.after_stop.pop(0) if self.after_stop else "IDLE"
            )
            self.on_state(
                SimpleNamespace(key=0, position=0.3, current_operation=operation)
            )

    def next_action_verb(self):
        """The verb of the next Door action line: a list is used up in order, a string repeats."""
        verb = getattr(self, "action_verb", "CLOSE")
        return verb.pop(0) if isinstance(verb, list) else verb

    def button_command(self, key):
        self.sent.append(f"press {self.entities[key].object_id}")

    def switch_command(self, key, state):
        self.sent.append(f"switch {state}")

    def select_command(self, key, value):
        self.sent.append(f"select {value}")

    def number_command(self, key, value):
        self.sent.append(f"number {value}")

    async def execute_service(self, svc, values):
        if self.steps_fail:
            raise RuntimeError("steps failed")
        self.sent.append(f"steps {values}")
        self.encoder -= values["dir"] * int(values["n"] * self.steps_counted)
        self.on_state(SimpleNamespace(key=1, state=self.encoder))

    async def disconnect(self):
        pass


PARKED: list[asyncio.Event] = []


@pytest.fixture(autouse=True)
def no_waits(monkeypatch):
    """drive.py's short sleeps become instant; a long one (>= 5 s) parks until the test cancels it."""
    PARKED.clear()

    async def fast_sleep(seconds):
        if seconds < 5:
            await REAL_SLEEP(0)
            return
        for event in PARKED:
            event.set()
        await REAL_SLEEP(3600)

    monkeypatch.setattr(drive.asyncio, "sleep", fast_sleep)


def run_plan(
    monkeypatch,
    client,
    plan,
    settle=0.0,
    no_motion_check=False,
    *,
    position_check=False,
):
    async def fake_connect(host, key, timeout=60, on_stop=None):
        client.on_stop = on_stop
        return client

    monkeypatch.setattr(drive, "connect", fake_connect)
    args = argparse.Namespace(
        host="device",
        key=None,
        log=None,
        filter=".",
        settle=settle,
        no_motion_check=no_motion_check,
        no_position_check=not position_check,
        steps=drive.parse_plan(plan),
    )
    return drive.run(args)


@pytest.mark.parametrize(
    "plan",
    [
        "open,pos=oops,stop",
        "open,stpo,stop",
        "open*2",
        "wait=x",
        "restart,open",
        "pos=101",
        "open@abc",
        "soft=2",
    ],
)
def test_invalid_tokens_are_rejected_before_connecting(plan):
    with pytest.raises(SystemExit):
        drive.parse_plan(plan)


def test_missing_entity_sends_nothing(monkeypatch):
    client = FakeClient()
    with pytest.raises(SystemExit, match="missing_button"):
        asyncio.run(run_plan(monkeypatch, client, "open,press=missing_button,stop"))
    assert client.sent == []


def test_complete_plan_sends_no_extra_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(run_plan(monkeypatch, client, "open,stop"))
    assert client.sent == ["position 1.0", "stop"]


async def cancel_when_parked(coro):
    """Cancel the plan once it waits in a long sleep (a delay or the settle), whatever the runner speed."""
    parked = asyncio.Event()
    PARKED.append(parked)
    task = asyncio.ensure_future(coro)
    await asyncio.wait_for(parked.wait(), 10)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task


def test_cancel_during_a_delay_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open,wait=30")))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_during_settle_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open", settle=30)))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_after_press_toggle_door_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(
            run_plan(monkeypatch, client, "press=toggle_door", settle=30)
        )
    )
    assert client.sent == ["press toggle_door", "stop"]


def test_cancel_during_the_close_warning_sends_stop(monkeypatch):
    """The door is about to close, although the cover does not show it yet."""
    client = FakeClient(entities=[*ENTITIES, "close_with_warning"], start=1.0)
    asyncio.run(
        cancel_when_parked(
            run_plan(monkeypatch, client, "press=close_with_warning,wait=12")
        )
    )
    assert client.sent == ["press close_with_warning", "stop"]


def test_cancel_after_close_with_warning_of_an_opening_door_sends_stop(monkeypatch):
    """It stops first, and then closes after the warning."""
    client = FakeClient(entities=[*ENTITIES, "close_with_warning"], start=0.5)
    plan = "pos=100,press=close_with_warning,wait=12"
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, plan, no_motion_check=True))
    )
    assert client.sent == ["position 1.0", "press close_with_warning", "stop"]


def test_close_with_warning_that_moves_nothing_fails(monkeypatch):
    client = FakeClient(entities=[*ENTITIES, "close_with_warning"], start=1.0)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "press=close_with_warning"))
    assert client.sent == ["press close_with_warning", "stop"]


def test_close_with_warning_at_closed_is_not_expected_to_move_it(monkeypatch):
    client = FakeClient(entities=[*ENTITIES, "close_with_warning"])
    asyncio.run(run_plan(monkeypatch, client, "press=close_with_warning"))
    assert client.sent == ["press close_with_warning"]


def test_failure_after_a_door_command_sends_stop(monkeypatch):
    client = FakeClient(steps_fail=True)
    with pytest.raises(RuntimeError):
        asyncio.run(run_plan(monkeypatch, client, "open,up*3"))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_with_no_door_command_sends_nothing(monkeypatch):
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, "loglevel=Verbose,wait=30"))
    )
    assert client.sent == ["select Verbose"]


def test_unknown_loglevel_sends_nothing(monkeypatch):
    client = FakeClient()
    with pytest.raises(SystemExit, match="Debug"):
        asyncio.run(run_plan(monkeypatch, client, "open,loglevel=Debug"))
    assert client.sent == []


def test_steps_all_counted_pass(monkeypatch):
    client = FakeClient()
    asyncio.run(run_plan(monkeypatch, client, "up*5,dn*2"))


def test_steps_not_counted_fail(monkeypatch):
    client = FakeClient(steps_counted=0.6)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "up*5"))


def test_cleanup_never_sends_a_second_stop(monkeypatch, capsys):
    """A second Stop is a second toggle on a single-button opener; the script warns instead."""
    client = FakeClient()
    client.after_stop = ["IS_OPENING"]
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open", settle=30)))
    assert client.sent == ["position 1.0", "stop"]
    assert "the Stop is unconfirmed" in capsys.readouterr().out


def test_cleanup_quiet_when_the_door_stops(monkeypatch, capsys):
    client = FakeClient()
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open", settle=30)))
    assert client.sent == ["position 1.0", "stop"]
    assert "unconfirmed" not in capsys.readouterr().out


def test_lost_steps_in_a_batch_fail_even_when_the_net_is_zero(monkeypatch):
    client = FakeClient(steps_counted=0.0)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "up,dn"))


def test_rev_keeps_the_step_check(monkeypatch):
    client = FakeClient(steps_counted=0.0)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "rev=0,up*5"))


def test_restart_runs_the_checks_first(monkeypatch):
    client = FakeClient(moves=False)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open,restart"))
    assert "press restart" not in client.sent


@pytest.mark.parametrize(
    ("expected", "end"),
    [(True, "END restarted"), (False, "no proof of a restart")],
)
def test_only_a_device_that_says_goodbye_restarted(monkeypatch, capsys, expected, end):
    """A lost link ends the connection too."""
    client = FakeClient()
    client.button_command = lambda _key: asyncio.ensure_future(client.on_stop(expected))
    with contextlib.suppress(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "restart"))
    assert end in capsys.readouterr().out.splitlines()[-1]


def travel_client(counts):
    """Each press of a travel button reports the next list of encoder values."""
    client = FakeClient(entities=[*ENTITIES, "enc_fwd", "enc_back"])

    def press(key):
        client.sent.append(f"press {client.entities[key].object_id}")
        for value in counts.pop(0):
            client.on_state(SimpleNamespace(key=1, state=value))

    client.button_command = press
    return client


@pytest.mark.parametrize(
    ("plan", "counts", "missed"),
    [
        ("fwd", [[]], "fwd"),
        ("fwd,up", [[]], "fwd"),
        ("fwd,reset", [[], [0.0]], "fwd"),
        ("fwd,press=encoder_calibration_reset", [[], [0.0]], "fwd"),
        ("fwd,press=enc_back", [[-118.0], []], "press=enc_back"),
        ("fwd,back", [[-118.0], []], "back"),
        ("fwd,back", [[], [-118.0]], "fwd"),
    ],
)
def test_a_fake_travel_that_the_encoder_never_counted_is_incomplete(
    monkeypatch, capsys, plan, counts, missed
):
    client = travel_client(counts)
    client.entities.append(
        SimpleNamespace(
            object_id=drive.ENTITY["reset"], key=len(client.entities), options=[]
        )
    )
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, plan))
    assert f"counted no step of the fake travel {missed}\n" in capsys.readouterr().out


@pytest.mark.parametrize("travel", ["back", "press=enc_back"])
def test_a_fake_travel_is_no_answer_to_an_ignored_close(monkeypatch, travel):
    """The travel moves the cover by itself."""
    client = travel_client([[-118.0]])
    client.moves, client.start = False, 1.0
    press = client.button_command

    def travel_moves_the_cover(key):
        press(key)
        closing = SimpleNamespace(name="IS_CLOSING")
        client.on_state(SimpleNamespace(key=0, position=0.9, current_operation=closing))

    client.button_command = travel_moves_the_cover
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, f"close,{travel}"))


def test_fake_travels_that_count_pass(monkeypatch):
    client = travel_client([[-118.0], [-117.0]])
    asyncio.run(run_plan(monkeypatch, client, "fwd,back"))


@pytest.mark.parametrize(
    ("before", "plan", "noted"),
    [
        ([], "fwd", False),
        ([], "reset,fwd", True),
        ([], "up,fwd", True),
        ([-116.0], "wait=1,fwd", True),
    ],
)
def test_a_fake_travel_sent_while_the_count_moves_is_noted(
    monkeypatch, capsys, before, plan, noted
):
    """A late report of the step before counts for the travel."""
    client = travel_client([[0.0], [-118.0]] if "reset" in plan else [[-118.0]])
    client.entities.append(
        SimpleNamespace(
            object_id=drive.ENTITY["reset"], key=len(client.entities), options=[]
        )
    )
    subscribe = client.subscribe_logs

    def report_before(cb, log_level=None):
        subscribe(cb, log_level)
        for value in before:
            client.on_state(SimpleNamespace(key=1, state=value))

    client.subscribe_logs = report_before
    asyncio.run(run_plan(monkeypatch, client, plan))
    assert ("fake travel not proven: fwd;" in capsys.readouterr().out) is noted


def test_the_first_encoder_report_is_no_fake_travel(monkeypatch, capsys):
    client = travel_client([[-117.0]])
    subscribe = client.subscribe_states

    def without_encoder(cb):
        subscribe(lambda s: cb(s) if s.key != 1 else None)
        client.on_state = cb

    client.subscribe_states = without_encoder
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "fwd"))
    assert "counted no step" in capsys.readouterr().out


def test_no_starting_state_sends_nothing(monkeypatch):
    client = FakeClient(start=None)
    with pytest.raises(SystemExit, match="starting state"):
        asyncio.run(run_plan(monkeypatch, client, "open"))
    assert client.sent == []


def test_ignored_door_command_is_incomplete(monkeypatch):
    client = FakeClient(moves=False)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open"))
    assert client.sent[0] == "position 1.0"


def test_ignored_door_command_allowed_with_no_motion_check(monkeypatch):
    client = FakeClient(moves=False)
    asyncio.run(run_plan(monkeypatch, client, "open", no_motion_check=True))


def test_open_at_open_needs_no_motion(monkeypatch):
    client = FakeClient(moves=False, start=1.0)
    asyncio.run(run_plan(monkeypatch, client, "open"))


def test_cancel_after_the_plans_stop_sends_no_second_stop(monkeypatch):
    """A second Stop is another toggle on a single-button opener."""
    client = FakeClient()
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open,stop,wait=30")))
    assert client.sent == ["position 1.0", "stop"]


def test_stop_before_the_door_reacts_fails(monkeypatch):
    """The cover changing only after the Stop does not count as a reaction to the Open."""
    client = FakeClient(moves=False)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open,stop"))


def test_cancel_after_a_stopping_toggle_sends_no_stop(monkeypatch, capsys):
    """A toggle sent while the door moves is the stop attempt; a cleanup pulse would restart the door."""
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, "open,wait=2,toggle,wait=30"))
    )
    assert client.sent == ["position 1.0", "press toggle_door"]
    assert "NOT SENT stop: the plan already sent toggle" in capsys.readouterr().out


def test_failure_after_the_plans_stop_warns(monkeypatch, capsys):
    client = FakeClient()
    asyncio.run(cancel_when_parked(run_plan(monkeypatch, client, "open,stop,wait=30")))
    assert "NOT SENT stop: the plan already sent stop" in capsys.readouterr().out


def test_press_of_another_button_keeps_the_cleanup_stop(monkeypatch):
    """Only a door button press is a stop attempt; a status query while the door moves is not."""
    client = FakeClient(entities=[*ENTITIES, "query_status"])
    asyncio.run(
        cancel_when_parked(
            run_plan(monkeypatch, client, "open,press=query_status,wait=30")
        )
    )
    assert client.sent == ["position 1.0", "press query_status", "stop"]


def test_ignored_door_button_press_fails(monkeypatch):
    """press=toggle_door is checked like toggle: a door that never changes its operation fails."""
    client = FakeClient()
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "press=toggle_door"))


@pytest.mark.parametrize(("acknowledged", "passes"), [(True, True), (False, False)])
def test_dry_contact_command_then_steps(monkeypatch, capsys, acknowledged, passes):
    """On a dry contact bench the cover moves only with the injected steps; the Door action line is the reaction."""
    client = FakeClient(moves=False, start=1.0)
    client.logs_actions = acknowledged
    plan = run_plan(monkeypatch, client, "close,dn*3")
    if passes:
        asyncio.run(plan)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(plan)
        assert "needs loglevel=Verbose" in capsys.readouterr().out


@pytest.mark.parametrize(("verb", "passes"), [("TOGGLE", True), ("STOP", False)])
def test_only_a_matching_door_action_answers_a_command(monkeypatch, verb, passes):
    """The firmware's own STOP (a position timer) is not the answer to a Close it ignored."""
    client = FakeClient(moves=False, start=1.0)
    client.logs_actions = True
    client.action_verb = verb
    plan = run_plan(monkeypatch, client, "close,dn*3")
    if passes:
        asyncio.run(plan)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(plan)


def test_pos_without_verbose_warns(monkeypatch, capsys):
    asyncio.run(run_plan(monkeypatch, FakeClient(), "pos=50"))
    assert "pos= without loglevel=Verbose" in capsys.readouterr().out


def test_soft_stop_switch(monkeypatch):
    client = FakeClient(entities=[*ENTITIES, "enc_soft_stop"])
    asyncio.run(run_plan(monkeypatch, client, "soft=0,soft=1"))
    assert client.sent == ["switch False", "switch True"]


def test_cancel_during_a_reversal_sends_no_stop(monkeypatch, capsys):
    """Close while opening makes the firmware stop the door first; a cleanup Stop could restart it."""
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, "open,wait=2,close,wait=30"))
    )
    assert client.sent == ["position 1.0", "position 0.0"]
    assert "unfinished reversal" in capsys.readouterr().out


def test_reversal_counts_as_moving_once_the_new_move_starts(monkeypatch):
    """After the cover rests and moves the other way, a failure stops it again."""
    client = FakeClient()
    plan = run_plan(monkeypatch, client, "open,wait=2,close,wait=30")

    async def go():
        task = asyncio.ensure_future(plan)
        parked = asyncio.Event()
        PARKED.append(parked)
        await asyncio.wait_for(parked.wait(), 10)  # parked in wait=30, after the close
        idle, closing = SimpleNamespace(name="IDLE"), SimpleNamespace(name="IS_CLOSING")
        client.on_state(SimpleNamespace(key=0, position=0.4, current_operation=idle))
        client.on_state(
            SimpleNamespace(key=0, position=0.38, current_operation=closing)
        )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    assert client.sent == ["position 1.0", "position 0.0", "stop"]


def test_direct_reversal_counts_as_moving_once_the_asked_direction_shows(monkeypatch):
    """A Security+ 2.0 opener can go from OPENING straight to CLOSING; that is the new move."""
    client = FakeClient()
    plan = run_plan(monkeypatch, client, "open,wait=2,close,wait=30")

    async def go():
        task = asyncio.ensure_future(plan)
        parked = asyncio.Event()
        PARKED.append(parked)
        await asyncio.wait_for(parked.wait(), 10)  # parked in wait=30, after the close
        opening, closing = (
            SimpleNamespace(name="IS_OPENING"),
            SimpleNamespace(name="IS_CLOSING"),
        )
        client.on_state(SimpleNamespace(key=0, position=0.6, current_operation=opening))
        client.on_state(
            SimpleNamespace(key=0, position=0.58, current_operation=closing)
        )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    assert client.sent == ["position 1.0", "position 0.0", "stop"]


def test_cancel_after_pos_100_while_opening_sends_stop(monkeypatch):
    """pos=100 is an Open to the cover, so while opening it does not stop the door first."""
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, "open,wait=2,pos=100,wait=30"))
    )
    assert client.sent == ["position 1.0", "position 1.0", "stop"]


def test_cancel_after_a_position_during_motion_sends_no_stop(monkeypatch, capsys):
    """pos= while the door moves is STOP then the move, even toward the same side."""
    client = FakeClient()
    asyncio.run(
        cancel_when_parked(run_plan(monkeypatch, client, "open,wait=2,pos=50,wait=30"))
    )
    assert client.sent == ["position 1.0", "position 0.5"]
    assert "unfinished reversal" in capsys.readouterr().out


def test_cancel_after_the_firmwares_own_stop_sends_no_stop(monkeypatch, capsys):
    """pos=50 ends with the position timer's STOP; a cleanup Stop after it could restart the door."""
    client = FakeClient()
    plan = run_plan(monkeypatch, client, "pos=50,wait=30")

    async def go():
        task = asyncio.ensure_future(plan)
        parked = asyncio.Event()
        PARKED.append(parked)
        await asyncio.wait_for(parked.wait(), 10)
        client.log_cb(
            SimpleNamespace(message=b"[D][ratgdo_dry_contact:082]: Door action: STOP")
        )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    assert client.sent == ["position 0.5"]
    assert "the firmware's own STOP" in capsys.readouterr().out


def test_open_from_stopped_at_position_1_is_checked(monkeypatch):
    """STOPPED keeps position 1; an Open there must still be answered."""
    client = FakeClient(moves=False, start=1.0)
    client.decoded = "STOPPED"
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open"))


def test_ignored_position_during_motion_fails(monkeypatch):
    """pos=50 while opening stops the door first, so it needs an answer like any other command."""
    client = FakeClient()
    orig = client.cover_command

    def answer_only_the_first(key, position=None, stop=False):
        orig(key, position=position, stop=stop)
        client.moves = False  # the door ignores everything after the open

    client.cover_command = answer_only_the_first
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open,pos=50"))


def test_open_at_open_without_a_decoded_state_is_not_failed(monkeypatch, capsys):
    """A board already at OPEN before the run logs no new Door state; the Open is noted, not failed."""
    client = FakeClient(moves=False, start=1.0)
    client.decoded = None
    asyncio.run(run_plan(monkeypatch, client, "open"))
    assert "not checked: no decoded door state since connect" in capsys.readouterr().out


def test_closing_delay_token(monkeypatch):
    client = FakeClient(entities=[*ENTITIES, "closing_delay"])
    asyncio.run(run_plan(monkeypatch, client, "cdelay=5"))
    assert client.sent == ["number 5.0"]


def test_closing_delay_needs_the_entity(monkeypatch):
    with pytest.raises(SystemExit, match="closing_delay"):
        asyncio.run(run_plan(monkeypatch, FakeClient(), "cdelay=5"))


class StopsAfterFirstMove(FakeClient):
    """The cover reports the first command's motion, then only the injected steps move the door."""

    def cover_command(self, key, position=None, stop=False):
        super().cover_command(key, position=position, stop=stop)
        self.moves = False


@pytest.mark.parametrize(("first", "passes"), [("STOP", True), ("OPEN", False)])
def test_close_against_the_motion_is_answered_by_a_stop(monkeypatch, first, passes):
    """Close while opening stops the door first, so its first Door action line is a STOP."""
    client = StopsAfterFirstMove(start=0.5)
    client.logs_actions = True
    client.action_verb = ["OPEN", first]
    plan = run_plan(monkeypatch, client, "open,wait=2,close,dn*3")
    if passes:
        asyncio.run(plan)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(plan)


@pytest.mark.parametrize(
    ("first", "passes"), [("OPEN", True), ("STOP", False), ("CLOSE", False)]
)
def test_pos_is_answered_by_a_move_toward_its_target(monkeypatch, first, passes):
    """pos=80 from 0.5 at rest opens; an earlier move's STOP or a CLOSE does not answer it."""
    client = FakeClient(moves=False, start=0.5)
    client.logs_actions = True
    client.action_verb = first
    plan = run_plan(monkeypatch, client, "pos=80,up*3")
    if passes:
        asyncio.run(plan)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(plan)


@pytest.mark.parametrize(
    ("plan", "counts", "passes"),
    [
        ("rev=0,dn*3", 1, True),  # dn counts down with Encoder Reverse off
        ("rev=0,dn*3", -1, False),  # the right number of steps, the wrong way
        ("rev=1,dn*3", 1, True),  # Encoder Reverse on: only the count is checked
        ("rev=1,dn*3", -1, True),
    ],
)
def test_steps_must_count_the_right_way(monkeypatch, plan, counts, passes):
    client = FakeClient(steps_counted=counts)
    run = run_plan(monkeypatch, client, plan)
    if passes:
        asyncio.run(run)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(run)


def test_step_direction_unknown_is_noted(monkeypatch, capsys):
    asyncio.run(run_plan(monkeypatch, FakeClient(), "dn*3"))
    assert "step direction not checked" in capsys.readouterr().out


def test_pos_at_the_current_position_is_noted(monkeypatch, capsys):
    client = FakeClient(start=0.5)
    asyncio.run(run_plan(monkeypatch, client, "pos=50"))
    assert "pos=50 not checked" in capsys.readouterr().out


def test_a_refused_command_is_not_answered(monkeypatch, capsys):
    """The firmware's "Ignoring door action: OPEN" is a refusal, not the answer to the Open."""
    client = FakeClient(moves=False, start=0.5)
    client.logs_actions = True
    client.action_verb = "OPEN"
    original = client.cover_command

    def refusing(key, position=None, stop=False):
        client.logs_actions = False
        original(key, position=position, stop=stop)
        client.log_cb(
            SimpleNamespace(
                message=b"[W][ratgdo_dry_contact:064]: The door is already fully open."
                b" Ignoring door action: OPEN"
            )
        )

    client.cover_command = refusing
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open,up*3"))
    assert "ignored it" in capsys.readouterr().out


def test_a_new_move_after_the_plans_stop_gets_the_cleanup_stop(monkeypatch):
    """After the plan's Stop the cover rests; if it then moves again, a failure stops it."""
    client = FakeClient()
    plan = run_plan(monkeypatch, client, "open,wait=2,stop,wait=30")

    async def go():
        task = asyncio.ensure_future(plan)
        parked = asyncio.Event()
        PARKED.append(parked)
        await asyncio.wait_for(parked.wait(), 10)  # parked in wait=30, after the stop
        idle, opening = SimpleNamespace(name="IDLE"), SimpleNamespace(name="IS_OPENING")
        client.on_state(SimpleNamespace(key=0, position=0.4, current_operation=opening))
        client.on_state(SimpleNamespace(key=0, position=0.4, current_operation=idle))
        client.on_state(
            SimpleNamespace(key=0, position=0.42, current_operation=opening)
        )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    assert client.sent == ["position 1.0", "stop", "stop"]


class SecondCommandReports(FakeClient):
    """The first command's move shows as usual; the second command is followed by one operation."""

    def __init__(self, second_op, **kwargs):
        super().__init__(**kwargs)
        self.second_op = second_op
        self.door_commands = 0

    def cover_command(self, key, position=None, stop=False):
        self.door_commands += 1
        if self.door_commands == 1:
            super().cover_command(key, position=position, stop=stop)
            return
        self.sent.append("stop" if stop else f"position {position}")
        op = SimpleNamespace(name=self.second_op)
        self.on_state(SimpleNamespace(key=0, position=0.6, current_operation=op))


@pytest.mark.parametrize(("op", "passes"), [("IS_CLOSING", True), ("IDLE", False)])
def test_the_previous_move_ending_does_not_answer_a_command(monkeypatch, op, passes):
    """open then close: the open finishing (IDLE) is a change, but only CLOSING answers the Close."""
    client = SecondCommandReports(op, start=0.5)
    plan = run_plan(monkeypatch, client, "open,wait=2,close")
    if passes:
        asyncio.run(plan)
    else:
        with pytest.raises(SystemExit):
            asyncio.run(plan)


def test_a_failed_run_names_the_saved_numbers_it_changed(monkeypatch, capsys):
    client = FakeClient(entities=[*ENTITIES, "closing_delay"], moves=False, start=0.5)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "cdelay=5,open"))
    assert "WARNING: closing_delay is left" in capsys.readouterr().out


def test_a_toggle_that_reverses_the_door_rearms_the_cleanup_stop(monkeypatch):
    """A Toggle while closing can turn the door straight to OPENING: that is a new move."""
    client = FakeClient(start=0.5)
    plan = run_plan(monkeypatch, client, "close,wait=2,toggle,wait=30")

    async def go():
        task = asyncio.ensure_future(plan)
        parked = asyncio.Event()
        PARKED.append(parked)
        await asyncio.wait_for(parked.wait(), 10)  # parked in wait=30, after the toggle
        opening = SimpleNamespace(name="IS_OPENING")
        client.on_state(
            SimpleNamespace(key=0, position=0.45, current_operation=opening)
        )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task

    asyncio.run(go())
    assert client.sent[-1] == "stop"


def end_lines(capsys) -> list[str]:
    """The run's END lines, without their timestamps; END must be the last thing it says."""
    lines = [line.split(" ", 1)[1] for line in capsys.readouterr().out.splitlines()]
    assert lines[-1].startswith("END ")
    return [line for line in lines if line.startswith("END ")]


@pytest.mark.parametrize("plan", ["open", "open,restart"])
def test_failed_end_checks_leave_no_success_line(monkeypatch, capsys, plan):
    client = FakeClient(moves=False)
    with pytest.raises(SystemExit) as stop:
        asyncio.run(run_plan(monkeypatch, client, plan))
    assert stop.value.code == 1
    assert end_lines(capsys) == ["END incomplete: the door did not react to open"]


def test_a_passing_run_ends_with_the_door(monkeypatch, capsys):
    asyncio.run(run_plan(monkeypatch, FakeClient(), "open,stop"))
    (end,) = end_lines(capsys)
    assert end.startswith("END door=(0.3, 'IDLE')")


class LateReport(FakeClient):
    """On a slow link the last steps show up after the time the batch takes."""

    late = 5  # of drive.py's waits

    async def execute_service(self, svc, values):
        self.encoder -= values["dir"] * values["n"]
        self.sent.append(f"steps {values}")

        async def report():
            for _ in range(self.late):
                await REAL_SLEEP(0)
            self.on_state(SimpleNamespace(key=1, state=self.encoder))

        self.report = asyncio.create_task(report())


def test_steps_that_are_reported_late_are_waited_for(monkeypatch, capsys):
    asyncio.run(run_plan(monkeypatch, LateReport(), "up*20"))
    assert "END door=" in capsys.readouterr().out


def test_steps_that_never_arrive_end_the_wait(monkeypatch, capsys):
    client = LateReport()
    client.late = 1000
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "up*20"))
    assert "counted 0 of 20 steps" in capsys.readouterr().out


class SwappedEncoder(FakeClient):
    """Counts the wrong way during the move; the end report puts the position right."""

    shown = (0.5, 0.4, 0.3, 0.2)

    def cover_command(self, key, position=None, stop=False):
        self.sent.append(f"position {position}")
        for at, name in [*((p, "IS_OPENING") for p in self.shown), (1.0, "IDLE")]:
            self.encoder -= 1
            self.on_state(SimpleNamespace(key=1, state=self.encoder))
            self.on_state(
                SimpleNamespace(
                    key=0,
                    position=at,
                    current_operation=SimpleNamespace(name=name),
                )
            )


def test_a_position_that_runs_back_during_the_move_is_incomplete(monkeypatch, capsys):
    client = SwappedEncoder(start=0.5)
    with pytest.raises(SystemExit) as stop:
        asyncio.run(run_plan(monkeypatch, client, "open", position_check=True))
    assert stop.value.code == 1
    assert "ran back by 0.30" in capsys.readouterr().out
    client = SwappedEncoder(start=0.5)
    asyncio.run(run_plan(monkeypatch, client, "open"))
    assert "NOTE opening 0.50 -> 1.00: the position ran back" in capsys.readouterr().out


def test_a_position_that_jumps_at_the_end_is_incomplete(monkeypatch, capsys):
    client = SwappedEncoder(start=0.5)
    client.shown = (0.5, 0.5)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open", position_check=True))
    assert "did not follow" in capsys.readouterr().out


def test_a_jump_that_learns_the_end_is_counted_and_not_a_failure(monkeypatch, capsys):
    client = SwappedEncoder(start=0.5)
    client.shown = (0.5, 0.5)
    move = client.cover_command

    def learns(*args, **kwargs):
        move(*args, **kwargs)
        line = b"[D][ratgdo:264]: Encoder: initial upper(max) boundary set to 72"
        client.log_cb(SimpleNamespace(message=line))

    client.cover_command = learns
    asyncio.run(run_plan(monkeypatch, client, "open"))
    assert "the position in 1 of 1 moves was not judged" in capsys.readouterr().out


def test_a_move_too_short_to_judge_is_counted(monkeypatch, capsys):
    client = SwappedEncoder(start=0.5)
    client.cover_command = lambda key, position=None, stop=False: [
        client.on_state(
            SimpleNamespace(
                key=0, position=0.5, current_operation=SimpleNamespace(name=name)
            )
        )
        for name in ("IS_OPENING", "IDLE")
    ]
    asyncio.run(run_plan(monkeypatch, client, "open"))
    assert "the position in 1 of 1 moves was not judged" in capsys.readouterr().out


@pytest.mark.parametrize("client", [FakeClient(), FakeClient(start=0.0)])
def test_a_run_whose_moves_were_not_judged_is_incomplete(monkeypatch, capsys, client):
    """The door only shows a short move: nothing says that its position follows."""
    with pytest.raises(SystemExit) as stop:
        asyncio.run(run_plan(monkeypatch, client, "open,stop", position_check=True))
    assert stop.value.code == 1
    out = capsys.readouterr().out
    assert "END incomplete: the position was judged in no move" in out
    assert "--no-position-check" in out


def test_a_move_still_going_at_the_end_is_judged_by_the_time_of_the_check(
    monkeypatch, capsys
):
    """No encoder, and nothing is logged after the move has begun."""
    client = FakeClient(entities=["door", "light"])
    clock = [1_766_397_600.0]
    monkeypatch.setattr(drive.time, "time", lambda: clock[0])
    move = client.cover_command

    def frozen(*args, **kwargs):
        client.log_cb(SimpleNamespace(message=b"Set OPENING duration: 10.0s"))
        move(*args, **kwargs)

    async def later(_seconds):
        clock[0] += 5
        await REAL_SLEEP(0)

    client.cover_command = frozen
    monkeypatch.setattr(drive.asyncio, "sleep", later)
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "open", 5, position_check=True))
    assert "did not follow" in capsys.readouterr().out


def test_a_travel_of_the_fake_encoder_alone_is_incomplete(monkeypatch, capsys):
    """A calibration: no door command, and nothing to judge."""
    client = FakeClient(entities=[*ENTITIES, "enc_fwd"])

    def travel(_key):
        client.cover_command(0, position=0.0)
        client.on_state(SimpleNamespace(key=1, state=-237.0))

    client.button_command = travel
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, "fwd", position_check=True))
    assert "judged in no move" in capsys.readouterr().out


def test_a_move_that_the_cover_never_showed_is_incomplete(monkeypatch, capsys):
    """Dry contact without its encoder: the press went out, the position never changed."""
    client = FakeClient(moves=False)
    pressed = client.cover_command

    def acts(*args, **kwargs):
        pressed(*args, **kwargs)
        client.log_cb(SimpleNamespace(message=b"[V][ratgdo:1]: Door action: OPEN"))

    client.cover_command = acts
    plan = "loglevel=Verbose,open,up@10"
    with pytest.raises(SystemExit):
        asyncio.run(run_plan(monkeypatch, client, plan, position_check=True))
    assert "judged in no move" in capsys.readouterr().out


def test_a_good_move_and_a_plan_without_one_pass_the_position_check(
    monkeypatch, capsys
):
    client = SwappedEncoder(start=0.5)
    client.shown = (0.5, 0.6, 0.8, 0.9)
    asyncio.run(run_plan(monkeypatch, client, "open", position_check=True))
    asyncio.run(run_plan(monkeypatch, FakeClient(), "wait=1", position_check=True))
    assert "not judged" not in capsys.readouterr().out
