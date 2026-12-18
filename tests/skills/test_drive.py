"""Tests for the hardware-test skill's drive.py, with a fake API client (no device needed)."""

import argparse
import asyncio
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(
    0,
    str(
        Path(__file__).parent.parent.parent
        / ".agents"
        / "skills"
        / "hardware-test"
        / "scripts"
    ),
)

import drive  # noqa: E402

REAL_SLEEP = (
    asyncio.sleep
)  # drive.asyncio is the asyncio module, so the fixture patches it for everyone
ENTITIES = ["door", "encoder", "toggle_door", "restart", "log_level", "encoder_reverse"]


class FakeClient:
    """Records every command; the steps action can be told to fail."""

    def __init__(self, entities=ENTITIES, steps_fail=False):
        self.entities = [
            SimpleNamespace(object_id=name, key=i) for i, name in enumerate(entities)
        ]
        self.services = [SimpleNamespace(name="steps", args=[])]
        self.steps_fail = steps_fail
        self.sent = []

    async def list_entities_services(self):
        return self.entities, self.services

    def subscribe_states(self, cb):
        cb(
            SimpleNamespace(
                key=0, position=0.0, current_operation=SimpleNamespace(name="IDLE")
            )
        )
        cb(SimpleNamespace(key=1, state=-117.0))

    def subscribe_logs(self, cb, log_level=None):
        pass

    def cover_command(self, key, position=None, stop=False):
        self.sent.append("stop" if stop else f"position {position}")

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

    async def disconnect(self):
        pass


@pytest.fixture(autouse=True)
def no_waits(monkeypatch):
    """drive.py's own sleeps become instant except the ones a test wants to interrupt."""

    async def fast_sleep(seconds):
        await REAL_SLEEP(0 if seconds < 5 else 0.2)

    monkeypatch.setattr(drive.asyncio, "sleep", fast_sleep)


def run_plan(monkeypatch, client, plan, settle=0.0):
    async def fake_connect(host, key, tries=60, on_stop=None):
        return client

    monkeypatch.setattr(drive, "connect", fake_connect)
    args = argparse.Namespace(
        host="device",
        key=None,
        log=None,
        filter=".",
        settle=settle,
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


async def cancel_after(coro, seconds):
    task = asyncio.ensure_future(coro)
    await REAL_SLEEP(seconds)
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task


def test_cancel_during_a_delay_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(cancel_after(run_plan(monkeypatch, client, "open,wait=30"), 0.1))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_during_settle_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(cancel_after(run_plan(monkeypatch, client, "open", settle=30), 0.1))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_after_press_toggle_door_sends_stop(monkeypatch):
    client = FakeClient()
    asyncio.run(
        cancel_after(run_plan(monkeypatch, client, "press=toggle_door", settle=30), 0.1)
    )
    assert client.sent == ["press toggle_door", "stop"]


def test_failure_after_a_door_command_sends_stop(monkeypatch):
    client = FakeClient(steps_fail=True)
    with pytest.raises(RuntimeError):
        asyncio.run(run_plan(monkeypatch, client, "open,up*3"))
    assert client.sent == ["position 1.0", "stop"]


def test_cancel_with_no_door_command_sends_nothing(monkeypatch):
    client = FakeClient()
    asyncio.run(
        cancel_after(run_plan(monkeypatch, client, "loglevel=Verbose,wait=30"), 0.1)
    )
    assert client.sent == ["select Verbose"]
