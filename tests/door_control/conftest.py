"""Fixtures for the DoorControl host tests."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
import ctypes
import functools
import os

import pytest

from .door import VARIANTS, Door, build, compiler, load


@pytest.fixture(scope="session")
def door_lib(
    tmp_path_factory: pytest.TempPathFactory,
) -> Iterator[Callable[[str], ctypes.CDLL]]:
    """Build every variant at once on first use, and load each when a test needs it."""
    if compiler() is None:
        # In CI a lost toolchain must fail, not quietly skip the door coverage
        if os.environ.get("CI"):
            pytest.fail("no C++ compiler in CI")
        pytest.skip("no C++ compiler")
    out = tmp_path_factory.mktemp("door_control")
    failed: dict[str, str] = {}
    # Each build is a compiler subprocess, so threads run them all in parallel
    with ThreadPoolExecutor() as pool:
        builds = {variant: pool.submit(build, variant, out) for variant in VARIANTS}

        @functools.cache
        def get(variant: str) -> ctypes.CDLL:
            # A failed build fails every later test of that variant at once
            # instead of repeating the whole compiler error for each one
            if variant in failed:
                pytest.fail(failed[variant], pytrace=False)
            try:
                return load(builds[variant].result(), variant)
            except RuntimeError as err:
                failed[variant] = str(err)
                raise

        yield get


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
