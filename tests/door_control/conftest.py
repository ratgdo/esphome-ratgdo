"""Fixtures for the DoorControl host tests."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
import ctypes
import functools
import os
from pathlib import Path

import pytest

from .door import VARIANTS, Door, build, compiler, known_bug, load

# The cases main gets wrong of the tests marked some_known_bugs, one test id per line
KNOWN_BUG_CASES = Path(__file__).with_name("secplus1_known_bugs.txt")
KNOWN_BUG_TESTS = Path(__file__).with_name("test_secplus1_last_command.py")


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line(
        "markers", "some_known_bugs(reason): known_bug for the cases listed in a file"
    )


def pytest_collection_modifyitems(
    config: pytest.Config, items: list[pytest.Item]
) -> None:
    listed = set(KNOWN_BUG_CASES.read_text(encoding="utf-8").splitlines())
    marked = [item for item in items if item.get_closest_marker("some_known_bugs")]
    for item in marked:
        if item.name in listed:
            item.add_marker(known_bug(*item.get_closest_marker("some_known_bugs").args))
    # A run of single tests, or of the last failures, does not collect every case
    partial = config.getoption("lf") or any("::" in arg for arg in config.args)
    collected = any(item.path == KNOWN_BUG_TESTS for item in items)
    if collected and not partial and (stale := listed - {item.name for item in marked}):
        raise pytest.UsageError(
            f"{KNOWN_BUG_CASES.name}: no such test: {sorted(stale)}"
        )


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
    # Each build is a compiler subprocess, so threads run them in parallel
    with ThreadPoolExecutor(max_workers=os.cpu_count()) as pool:
        builds = {variant: pool.submit(build, variant, out) for variant in VARIANTS}

        @functools.cache
        def get(variant: str) -> ctypes.CDLL:
            # A future keeps its build error, so a broken variant compiles once
            # and fails each of its tests with the compiler output
            try:
                lib = builds[variant].result()
            except RuntimeError as err:
                pytest.fail(str(err), pytrace=False)
            return load(lib, variant)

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
def sp2_no_ttc_values(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 2.0 with no entity showing the auto close limit or countdown."""
    yield from _door(door_lib, "secplus2_no_ttc_values")


@pytest.fixture
def sp2_delay(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 2.0 with a closing delay (v32disco)."""
    yield from _door(door_lib, "secplus2_delay")


@pytest.fixture
def sp1(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 (v25iboard_secplusv1), with the real Secplus1 door sequencing."""
    yield from _door(door_lib, "secplus1")


@pytest.fixture
def sp1_enc(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 with an encoder (v25iboard_secplusv1_enc)."""
    yield from _door(door_lib, "secplus1_enc")


@pytest.fixture
def sp1_delay(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 with a closing delay (v32disco_secplusv1)."""
    yield from _door(door_lib, "secplus1_delay")


@pytest.fixture
def sp1_forced(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 with emulate_wall_panel: always: no wall panel search, emulation from the start."""
    yield from _door(door_lib, "secplus1_forced")


@pytest.fixture
def sp1_never(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 with emulate_wall_panel: never."""
    yield from _door(door_lib, "secplus1_never")


@pytest.fixture
def sp1_echo(door_lib: Callable[[str], ctypes.CDLL]) -> Iterator[Door]:
    """Security+ 1.0 on an ESP8266, whose UART hears the bytes ratgdo sends."""
    yield from _door(door_lib, "secplus1_echo")
