"""Host tests for what the cover shows between a restart and the opener's first report."""

from __future__ import annotations

import ctypes
import os
from pathlib import Path
import shutil
import subprocess

import pytest

from tests.door_control.door import COMPONENT, compiler, real_headers

HERE = Path(__file__).resolve().parent
DOOR_STUBS = HERE.parent / "door_control" / "stubs"

# DoorState values (ratgdo_state.h)
DOOR_OPEN, DOOR_CLOSED = 1, 2
OPEN, HALFWAY, CLOSED = 1.0, 0.5, 0.0


def _build(out: Path, protocol: str) -> Path:
    """Compile harness.cpp with a copy of the real cover next to the stub hub."""
    src = out / "src"
    shutil.copytree(COMPONENT / "cover", src / "cover")
    shutil.copyfile(HERE / "ratgdo.h", src / "ratgdo.h")
    (src / "ratgdo_state.h").write_text(
        f'#pragma once\n#include "{COMPONENT / "ratgdo_state.h"}"\n'
    )
    # The door_control stub of log.h has the macros common.h defines
    (src / "common.h").write_text('#pragma once\n#include "esphome/core/log.h"\n')
    lib = out / f"cover_{protocol}.so"
    cmd = [
        compiler(),
        "-std=gnu++20",
        "-O1",
        "-Wall",
        "-Werror",
        "-shared",
        "-fPIC",
        f"-DPROTOCOL_{protocol}",
        f"-I{src}",
        f"-I{HERE / 'stubs'}",
        f"-I{DOOR_STUBS}",
        f"-I{real_headers(out)}",
        str(HERE / "harness.cpp"),
        "-o",
        str(lib),
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if result.returncode:
        pytest.fail(
            f"building the cover harness failed:\n{result.stderr}", pytrace=False
        )
    return lib


def _load(out: Path, protocol: str) -> ctypes.CDLL:
    if compiler() is None:
        if os.environ.get("CI"):
            pytest.fail("no C++ compiler in CI")
        pytest.skip("no C++ compiler")
    lib = ctypes.CDLL(str(_build(out, protocol)))
    lib.cover_boot.argtypes = [ctypes.c_float]
    lib.cover_door_state.argtypes = [ctypes.c_int, ctypes.c_float]
    for name in ("cover_position", "cover_hub_restored"):
        getattr(lib, name).restype = ctypes.c_float
    return lib


@pytest.fixture(scope="module", params=["SECPLUSV1", "SECPLUSV2"])
def secplus(
    request: pytest.FixtureRequest, tmp_path_factory: pytest.TempPathFactory
) -> ctypes.CDLL:
    return _load(tmp_path_factory.mktemp("cover"), request.param)


@pytest.fixture(scope="module")
def dry_contact(tmp_path_factory: pytest.TempPathFactory) -> ctypes.CDLL:
    return _load(tmp_path_factory.mktemp("cover"), "DRYCONTACT")


@pytest.mark.parametrize("saved", [OPEN, HALFWAY, CLOSED])
def test_restart_shows_the_saved_position(secplus: ctypes.CDLL, saved: float) -> None:
    """#461: a closed door read open until the opener's first report."""
    secplus.cover_boot(saved)
    assert secplus.cover_position() == saved
    assert secplus.cover_hub_restored() == saved


def test_restart_publishes_nothing(secplus: ctypes.CDLL) -> None:
    """The saved position is not news: no automation runs for it."""
    secplus.cover_boot(CLOSED)
    assert secplus.cover_publishes() == 0


def test_first_report_replaces_the_saved_position(secplus: ctypes.CDLL) -> None:
    """The door was opened while ratgdo was off."""
    secplus.cover_boot(CLOSED)
    secplus.cover_door_state(DOOR_OPEN, OPEN)
    assert secplus.cover_position() == OPEN
    assert secplus.cover_publishes() == 1


def test_first_start_reads_open(secplus: ctypes.CDLL) -> None:
    """Nothing saved yet: ESPHome's default stays."""
    secplus.cover_boot_unsaved()
    assert secplus.cover_position() == OPEN


def test_dry_contact_does_not_show_a_saved_closed(dry_contact: ctypes.CDLL) -> None:
    """A door between its limit switches is never reported, so a saved CLOSED would stay."""
    dry_contact.cover_boot(CLOSED)
    assert dry_contact.cover_position() == OPEN
    assert dry_contact.cover_hub_restored() == CLOSED


def test_dry_contact_shows_the_closed_limit(dry_contact: ctypes.CDLL) -> None:
    dry_contact.cover_boot(CLOSED)
    dry_contact.cover_door_state(DOOR_CLOSED, CLOSED)
    assert dry_contact.cover_position() == CLOSED
