"""Fixtures for the DoorControl host tests."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes

import pytest

from .door import Door, build, compiler, load


@pytest.fixture(scope="session")
def door_libs(tmp_path_factory: pytest.TempPathFactory) -> dict[str, ctypes.CDLL]:
    """Build each variant once per session, on first use."""
    if compiler() is None:
        pytest.skip("no C++ compiler")
    return {"_dir": tmp_path_factory.mktemp("door_control")}  # type: ignore[dict-item]


def _door(door_libs: dict, variant: str) -> Iterator[Door]:
    if variant not in door_libs:
        door_libs[variant] = load(build(variant, door_libs["_dir"]))
    door = Door(door_libs[variant])
    yield door
    door.close_handle()


@pytest.fixture
def dc(door_libs: dict) -> Iterator[Door]:
    """Dry contact with an encoder (v25iboard_drycontact_enc, v32disco_drycontact_enc)."""
    yield from _door(door_libs, "drycontact_enc")


@pytest.fixture
def dc_delay(door_libs: dict) -> Iterator[Door]:
    """Dry contact with an encoder and a closing delay."""
    yield from _door(door_libs, "drycontact_enc_delay")


@pytest.fixture
def sp2_enc(door_libs: dict) -> Iterator[Door]:
    """Security+ 2.0 with an encoder (v25iboard_enc)."""
    yield from _door(door_libs, "secplus2_enc")


@pytest.fixture
def sp2(door_libs: dict) -> Iterator[Door]:
    """Security+ 2.0 without an encoder."""
    yield from _door(door_libs, "secplus2")
