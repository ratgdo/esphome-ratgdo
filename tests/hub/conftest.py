"""Builds and boots the firmware of each test file: its YAML, with the .cpp named after the file."""

from __future__ import annotations

from collections.abc import Iterator
import ctypes
from pathlib import Path

import pytest

from .firmware import HERE, boot, build_firmware


@pytest.fixture(scope="module")
def library(
    request: pytest.FixtureRequest, tmp_path_factory: pytest.TempPathFactory
) -> Path:
    name = request.path.stem.removeprefix("test_")
    return build_firmware(
        request.module.YAML, HERE / f"{name}.cpp", tmp_path_factory.mktemp(name)
    )


@pytest.fixture
def firmware(library: Path, tmp_path: Path) -> Iterator[ctypes.CDLL]:
    with boot(library, tmp_path) as booted:
        yield booted
