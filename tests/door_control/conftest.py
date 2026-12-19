"""Fixtures for the DoorControl host tests."""

from __future__ import annotations

from collections.abc import Callable, Iterator
import ctypes
import functools
import os

import pytest

from .door import Door, build, compiler, load


@pytest.fixture(scope="session")
def door_lib(
    tmp_path_factory: pytest.TempPathFactory,
) -> Callable[[str], ctypes.CDLL]:
    """Build each variant once per session, on first use."""
    if compiler() is None:
        # In CI a lost toolchain must fail, not quietly skip the door coverage
        if os.environ.get("CI"):
            pytest.fail("no C++ compiler in CI")
        pytest.skip("no C++ compiler")
    out = tmp_path_factory.mktemp("door_control")
    failed: dict[str, str] = {}

    @functools.cache
    def get(variant: str) -> ctypes.CDLL:
        # A failed build fails every later test of that variant at once instead
        # of compiling again for each one
        if variant in failed:
            pytest.fail(failed[variant], pytrace=False)
        try:
            return load(build(variant, out), variant)
        except RuntimeError as err:
            failed[variant] = str(err)
            raise

    return get


def _door(door_lib: Callable[[str], ctypes.CDLL], variant: str) -> Iterator[Door]:
    door = Door(door_lib(variant))
    yield door
    door.close_handle()


@pytest.fixture
def dc(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Dry contact with an encoder (v25iboard_drycontact_enc, v32disco_drycontact_enc)."""
    yield from _door(door_lib, "drycontact_enc")


@pytest.fixture
def dry(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Dry contact with limit switches and no encoder (v25iboard_drycontact)."""
    yield from _door(door_lib, "drycontact")


@pytest.fixture
def dry_delay(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Dry contact with limit switches, no encoder and a closing delay (v32disco_drycontact)."""
    yield from _door(door_lib, "drycontact_delay")


@pytest.fixture
def dc_delay(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Dry contact with an encoder and a closing delay."""
    yield from _door(door_lib, "drycontact_enc_delay")


@pytest.fixture
def sp2_enc(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 2.0 with an encoder (v25iboard_enc)."""
    yield from _door(door_lib, "secplus2_enc")


@pytest.fixture
def sp2(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 2.0 without an encoder."""
    yield from _door(door_lib, "secplus2")


@pytest.fixture
def sp2_delay(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 2.0 with a closing delay (v32disco)."""
    yield from _door(door_lib, "secplus2_delay")


@pytest.fixture
def sp1(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 (v25iboard_secplusv1), with the real Secplus1 door sequencing."""
    yield from _door(door_lib, "secplus1")


@pytest.fixture
def sp1_forced(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 with force_emulate: no wall panel search, emulation from the start."""
    yield from _door(door_lib, "secplus1_forced")
