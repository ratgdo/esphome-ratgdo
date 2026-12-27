"""Tests for the hardware-test skill's snapshot.py, with a fake API client."""

import argparse
import asyncio
from types import SimpleNamespace

import pytest
import snapshot  # the path comes from conftest.py

REAL_SLEEP = asyncio.sleep
REAL_WAIT_FOR = asyncio.wait_for


def entity(object_id, key):
    return SimpleNamespace(
        object_id=object_id,
        key=key,
        name=object_id,
        icon="",
        entity_category=SimpleNamespace(name="NONE"),
    )


class FakeClient:
    def __init__(
        self,
        entities=("door", "restart"),
        drop_on_subscribe=False,
        drop_on_restart=True,
        goodbye=True,
    ):
        self.entities = [entity(n, i) for i, n in enumerate(entities)]
        self.drop_on_subscribe = drop_on_subscribe
        self.drop_on_restart = drop_on_restart
        self.goodbye = goodbye
        self.on_stop = None
        self.config_line = b"[C][ratgdo:184]: Setting up RATGDO..."

    async def device_info(self):
        return SimpleNamespace(esphome_version="dev", compilation_time="now")

    async def list_entities_services(self):
        return self.entities, []

    def button_command(self, key):
        if self.drop_on_restart:
            asyncio.ensure_future(self.on_stop(self.goodbye))

    def subscribe_states(self, cb):
        cb(SimpleNamespace(key=0, state=True))

    def subscribe_logs(self, cb, log_level=None, dump_config=False):
        cb(SimpleNamespace(message=self.config_line))
        if self.drop_on_subscribe:
            asyncio.ensure_future(self.on_stop(False))

    async def disconnect(self):
        pass


@pytest.fixture(autouse=True)
def no_waits(monkeypatch):
    async def fast_sleep(seconds):
        await REAL_SLEEP(0)

    async def fast_wait_for(aw, timeout):
        return await REAL_WAIT_FOR(aw, min(timeout, 0.05))

    monkeypatch.setattr(snapshot.asyncio, "sleep", fast_sleep)
    monkeypatch.setattr(snapshot.asyncio, "wait_for", fast_wait_for)


def run(monkeypatch, tmp_path, client, restart=False):
    async def fake_connect(host, key, timeout=60, on_stop=None):
        # a second connection must not share the first one's end
        assert client.on_stop is None or client.on_stop.__self__ is not on_stop.__self__
        client.on_stop = on_stop
        return client

    monkeypatch.setattr(snapshot, "connect", fake_connect)
    out = tmp_path / "snap.txt"
    asyncio.run(
        snapshot.run(
            argparse.Namespace(host="device", out=str(out), key=None, restart=restart)
        )
    )
    return out.read_text()


def test_capture_passes(monkeypatch, tmp_path):
    text = run(monkeypatch, tmp_path, FakeClient())
    assert "ENT SimpleNamespace door" in text
    assert "STATE door=True" in text


def test_restart_then_capture_passes(monkeypatch, tmp_path):
    text = run(monkeypatch, tmp_path, FakeClient(), restart=True)
    assert "connection dropped after restart" in text
    assert "reconnected after restart" in text


def test_empty_capture_fails(monkeypatch, tmp_path):
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, tmp_path, FakeClient(entities=()))
    assert exit_.value.code == 1


def test_drop_mid_capture_fails(monkeypatch, tmp_path):
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, tmp_path, FakeClient(drop_on_subscribe=True))
    assert exit_.value.code == 1


def test_restart_that_never_drops_fails(monkeypatch, tmp_path):
    with pytest.raises(SystemExit, match="never dropped"):
        run(monkeypatch, tmp_path, FakeClient(drop_on_restart=False), restart=True)


def test_a_lost_link_after_the_press_is_no_restart(monkeypatch, tmp_path):
    with pytest.raises(SystemExit, match="no proof of a restart"):
        run(monkeypatch, tmp_path, FakeClient(goodbye=False), restart=True)


def test_capture_without_the_ratgdo_dump_fails(monkeypatch, tmp_path):
    client = FakeClient()
    client.config_line = b"[C][wifi:123]: WiFi:"
    with pytest.raises(SystemExit) as exit_:
        run(monkeypatch, tmp_path, client)
    assert exit_.value.code == 1


def test_file_records_have_no_timestamps(monkeypatch, tmp_path):
    text = run(monkeypatch, tmp_path, FakeClient())
    assert all(not line.startswith("+") for line in text.splitlines())
