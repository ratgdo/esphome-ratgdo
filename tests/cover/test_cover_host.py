"""Host tests for what the cover shows between a restart and the opener's first report."""

from __future__ import annotations

import ctypes
from pathlib import Path
import shutil

import pytest

from tests.door_control.door import real_headers
from tests.host_build import COMPONENT, build_library, copy_source, require_compiler

HERE = Path(__file__).resolve().parent
DOOR_STUBS = HERE.parent / "door_control" / "stubs"

# DoorState values (ratgdo_state.h)
DOOR_UNKNOWN, DOOR_OPEN, DOOR_CLOSED, DOOR_OPENING, DOOR_CLOSING = 0, 1, 2, 4, 5
OPEN, HALFWAY, CLOSED = 1.0, 0.5, 0.0
IDLE, OPENING = 0, 1  # CoverOperation


def _build(out: Path, protocol: str) -> Path:
    """Compile harness.cpp with a copy of the real cover next to the stub hub."""
    src = out / "src"
    for source in (COMPONENT / "cover").glob("*.[ch]*"):
        copy_source(source, src / "cover" / source.name)
    shutil.copyfile(HERE / "ratgdo.h", src / "ratgdo.h")
    for header in ("common.h", "ratgdo_state.h"):
        (src / header).write_text(f'#pragma once\n#include "{COMPONENT / header}"\n')
    return build_library(
        out / f"cover_{protocol}.so",
        [
            f"-DPROTOCOL_{protocol}",
            f"-I{src}",
            f"-I{HERE / 'stubs'}",
            f"-I{DOOR_STUBS}",
            f"-I{real_headers(out)}",
            str(HERE / "harness.cpp"),
        ],
    )


def _load(out: Path, protocol: str) -> ctypes.CDLL:
    require_compiler()
    lib = ctypes.CDLL(str(_build(out, protocol)))
    lib.cover_boot.argtypes = [ctypes.c_float]
    lib.cover_door_state.argtypes = [ctypes.c_int, ctypes.c_float]
    for name in ("cover_position", "cover_saved", "cover_hub_restored"):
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


def test_a_door_no_longer_known_ends_the_move(secplus: ctypes.CDLL) -> None:
    """The opener can report a state ratgdo does not know."""
    secplus.cover_boot(CLOSED)
    secplus.cover_door_state(DOOR_OPENING, HALFWAY)
    assert secplus.cover_operation() == OPENING
    secplus.cover_door_state(DOOR_UNKNOWN, HALFWAY)
    assert (secplus.cover_operation(), secplus.cover_position()) == (IDLE, HALFWAY)


def test_an_opening_door_is_no_longer_saved_as_closed(secplus: ctypes.CDLL) -> None:
    """Saved once, as it starts: the flash is not written for each position of a move."""
    secplus.cover_boot(CLOSED)
    secplus.cover_door_state(DOOR_OPENING, CLOSED)
    assert secplus.cover_saved() == pytest.approx(0.01)
    secplus.cover_door_state(DOOR_OPENING, HALFWAY)
    assert secplus.cover_saved() == pytest.approx(0.01)
    secplus.cover_door_state(DOOR_OPEN, OPEN)
    assert secplus.cover_saved() == OPEN


def test_a_door_no_longer_known_keeps_what_was_saved(secplus: ctypes.CDLL) -> None:
    """No opening duration is learned, so the position is still 0."""
    secplus.cover_boot(CLOSED)
    secplus.cover_door_state(DOOR_OPENING, CLOSED)
    secplus.cover_door_state(DOOR_UNKNOWN, CLOSED)
    assert secplus.cover_saved() == pytest.approx(0.01)


def test_a_closing_door_keeps_what_was_saved(secplus: ctypes.CDLL) -> None:
    secplus.cover_boot(CLOSED)
    secplus.cover_door_state(DOOR_OPEN, OPEN)
    secplus.cover_door_state(DOOR_CLOSING, CLOSED)
    assert secplus.cover_saved() == OPEN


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
