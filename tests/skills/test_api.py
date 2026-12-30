"""_api.connect: retry while the device boots, stop at once on errors a retry cannot clear."""

import asyncio
from pathlib import Path
import sys
from types import SimpleNamespace

import _api  # the path comes from conftest.py
from aioesphomeapi import APIConnectionError, InvalidEncryptionKeyAPIError
import pytest


def fake_client(monkeypatch, errors):
    """APIClient whose connect raises each error in turn, then succeeds."""
    attempts = []

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        async def connect(self, login, on_stop=None):
            attempts.append(1)
            if errors:
                raise errors.pop(0)

    async def no_sleep(seconds):
        return None

    monkeypatch.setattr(_api, "APIClient", Client)
    monkeypatch.setattr(_api.asyncio, "sleep", no_sleep)
    return attempts


def test_a_wrong_key_stops_at_once(monkeypatch):
    attempts = fake_client(monkeypatch, [InvalidEncryptionKeyAPIError("bad key")])
    with pytest.raises(SystemExit, match="bad key"):
        asyncio.run(_api.connect("device", "key", timeout=60))
    assert len(attempts) == 1


def test_a_booting_device_is_retried(monkeypatch):
    attempts = fake_client(monkeypatch, [APIConnectionError("refused")] * 3)
    asyncio.run(_api.connect("device", None, timeout=60))
    assert len(attempts) == 4


def test_a_script_error_is_not_retried(monkeypatch):
    """Only connection errors mean the device may still be booting; anything else surfaces at once."""
    attempts = fake_client(monkeypatch, [TypeError("unexpected keyword")])
    with pytest.raises(TypeError):
        asyncio.run(_api.connect("device", None, timeout=60))
    assert len(attempts) == 1


def test_a_silent_device_ends_at_the_deadline(monkeypatch):
    """A try against a device that never answers takes 30 s; the limit is time, not tries."""
    clock = [0.0]
    attempts = []

    class Client:
        def __init__(self, *args, **kwargs):
            pass

        async def connect(self, login, on_stop=None):
            attempts.append(1)
            clock[0] += 30
            raise TimeoutError("no HelloResponse")

    async def no_sleep(seconds):
        clock[0] += seconds

    monkeypatch.setattr(_api, "APIClient", Client)
    monkeypatch.setattr(_api.asyncio, "sleep", no_sleep)
    monkeypatch.setattr(_api, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    with pytest.raises(SystemExit, match="no HelloResponse"):
        asyncio.run(_api.connect("device", None, timeout=60))
    assert len(attempts) == 2


@pytest.mark.parametrize(
    ("error", "end"),
    [
        (APIConnectionError("dropped"), "END incomplete: cut off by APIConnection"),
        (SystemExit("lost before 'close'"), "END incomplete: cut off by SystemExit"),
        (SystemExit(1), "END incomplete: cut off by SystemExit(1)"),
        (_api.RunFailed("1 toggle", word="FAIL"), "END FAIL: 1 toggle"),
    ],
)
def test_a_run_that_raises_ends_with_one_end_line(error, end):
    lines = []
    with pytest.raises(type(error)), _api.end_line(lines.append):
        raise error
    assert len(lines) == 1
    assert lines[0].startswith(end)


def test_a_failed_run_exits_1():
    assert _api.RunFailed("x").code == 1


async def restart(stops: list[bool]) -> None:
    """Restart a device whose connection then ends this often, each time with a goodbye or not."""
    link = _api.Link()

    async def end():
        for goodbye in stops:
            await link.on_stop(goodbye)

    tasks = []
    client = SimpleNamespace(
        button_command=lambda _key: tasks.append(asyncio.ensure_future(end()))
    )
    try:
        await link.restart(client, 9)
    finally:
        await tasks[0]


@pytest.mark.parametrize("stops", [[True], [True, False]])
def test_a_restart_is_proved_by_a_goodbye(stops):
    asyncio.run(restart(stops))


def test_only_the_first_end_of_a_connection_counts():
    with pytest.raises(SystemExit, match="no proof"):
        asyncio.run(restart([False, True]))


def test_a_restart_that_never_drops_the_connection(monkeypatch):
    wait_for = asyncio.wait_for
    monkeypatch.setattr(_api.asyncio, "wait_for", lambda aw, _: wait_for(aw, 0.01))
    with pytest.raises(SystemExit, match="never dropped"):
        asyncio.run(restart([]))


def test_no_script_hides_a_module_of_the_standard_library():
    """A script's own folder comes first: a dis.py there broke the API client."""
    scripts = {path.stem for path in Path(_api.__file__).parent.glob("*.py")}
    assert not scripts & sys.stdlib_module_names
