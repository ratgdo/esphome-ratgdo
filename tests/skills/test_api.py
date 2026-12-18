"""_api.connect: retry while the device boots, stop at once on errors a retry cannot clear."""

import asyncio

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
        asyncio.run(_api.connect("device", "key", tries=60))
    assert len(attempts) == 1


def test_a_booting_device_is_retried(monkeypatch):
    attempts = fake_client(monkeypatch, [APIConnectionError("refused")] * 3)
    asyncio.run(_api.connect("device", None, tries=60))
    assert len(attempts) == 4


def test_a_script_error_is_not_retried(monkeypatch):
    """Only connection errors mean the device may still be booting; anything else surfaces at once."""
    attempts = fake_client(monkeypatch, [TypeError("unexpected keyword")])
    with pytest.raises(TypeError):
        asyncio.run(_api.connect("device", None, tries=60))
    assert len(attempts) == 1
