"""Host tests for the lock: publish_lock_state() and RATGDOLock::control() from lock/ratgdo_lock.h."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from tests.door_control.door import COMPONENT, HUB_DEFINES, compiler, real_headers

HERE = Path(__file__).resolve().parent
DOOR_STUBS = HERE.parent / "door_control" / "stubs"

# Hub LockState values (ratgdo_state.h)
HUB_UNLOCKED, HUB_LOCKED, HUB_UNKNOWN = 0, 1, 2
# lock::LockState values (ESPHome's lock.h)
NONE, LOCKED, UNLOCKED, JAMMED = 0, 1, 2, 3
# lock_control() takes a negative state as a call without one
NO_STATE = -1


def _build(out: Path) -> Path:
    """Compile harness.cpp with a copy of the real ratgdo_lock.h next to the stub hub."""
    src = out / "src"
    (src / "lock").mkdir(parents=True)
    shutil.copyfile(
        COMPONENT / "lock" / "ratgdo_lock.h", src / "lock" / "ratgdo_lock.h"
    )
    shutil.copyfile(HERE / "ratgdo.h", src / "ratgdo.h")
    (src / "ratgdo_state.h").write_text(
        f'#pragma once\n#include "{COMPONENT / "ratgdo_state.h"}"\n'
    )
    lib = out / "lock_harness.so"
    cmd = [
        compiler(),
        "-std=gnu++20",
        "-O1",
        "-Wall",
        "-Werror",
        "-shared",
        "-fPIC",
        f"-I{src}",
        f"-I{HERE / 'stubs'}",
        f"-I{DOOR_STUBS}",
        *HUB_DEFINES,
        f"-I{real_headers(out)}",
        str(HERE / "harness.cpp"),
        "-o",
        str(lib),
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode:
        pytest.fail(
            f"building the lock harness failed:\n{result.stderr}", pytrace=False
        )
    return lib


@pytest.fixture(scope="module")
def lock_lib(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    if compiler() is None:
        if os.environ.get("CI"):
            pytest.fail("no C++ compiler in CI")
        pytest.skip("no C++ compiler")
    lib = ctypes.CDLL(str(_build(tmp_path_factory.mktemp("lock"))))
    for name in ("lock_reset", "lock_publish", "lock_control"):
        getattr(lib, name).restype = None
    lib.lock_published.argtypes = [ctypes.c_int]
    return lib


@pytest.fixture
def lock(lock_lib: ctypes.CDLL) -> Iterator[ctypes.CDLL]:
    lock_lib.lock_reset()
    yield lock_lib


def _published(lib: ctypes.CDLL) -> list[int]:
    return [lib.lock_published(i) for i in range(lib.lock_published_count())]


@pytest.mark.parametrize(
    ("hub_state", "expected"),
    [
        pytest.param(HUB_LOCKED, [LOCKED], id="locked"),
        pytest.param(HUB_UNLOCKED, [UNLOCKED], id="unlocked"),
        pytest.param(HUB_UNKNOWN, [], id="unknown"),
    ],
)
def test_publish_lock_state(
    lock: ctypes.CDLL, hub_state: int, expected: list[int]
) -> None:
    """The generated publisher maps LOCKED and UNLOCKED and skips UNKNOWN."""
    lock.lock_publish(hub_state)
    assert _published(lock) == expected
    assert (lock.lock_hub_locks(), lock.lock_hub_unlocks()) == (0, 0)


@pytest.mark.parametrize(
    ("state", "hub_calls", "expected"),
    [
        pytest.param(LOCKED, (1, 0), [LOCKED], id="locked"),
        pytest.param(UNLOCKED, (0, 1), [UNLOCKED], id="unlocked"),
        pytest.param(NO_STATE, (0, 0), [], id="no_state"),
        pytest.param(NONE, (0, 0), [], id="none"),
        pytest.param(JAMMED, (0, 0), [], id="jammed"),
    ],
)
def test_control(
    lock: ctypes.CDLL, state: int, hub_calls: tuple[int, int], expected: list[int]
) -> None:
    """control() tells the hub and publishes for LOCKED and UNLOCKED only."""
    lock.lock_control(state)
    assert (lock.lock_hub_locks(), lock.lock_hub_unlocks()) == hub_calls
    assert _published(lock) == expected
