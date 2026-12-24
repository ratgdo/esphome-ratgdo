"""Compiles the component's C++ for the host, for the tests that drive it through ctypes."""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess

COMPONENT = Path(__file__).resolve().parents[1] / "components" / "ratgdo"

# Set to 1 to have the builds record which lines the tests run, for gcovr
COVERAGE_ENV = "RATGDO_COVERAGE"


def compiler() -> str | None:
    """Return a C++ compiler, or None when the machine has none."""
    for name in ("c++", "g++", "clang++"):
        if path := shutil.which(name):
            return path
    return None


def optimization_flags() -> list[str]:
    """Without optimization every line keeps code of its own, so none is counted as another's."""
    if os.environ.get(COVERAGE_ENV) == "1":
        return ["-O0", "--coverage"]
    return ["-O1"]


def copy_source(source: Path, target: Path) -> None:
    """Copy a file of the component for a harness that builds it next to a stub hub. Errors and the
    coverage name the original."""
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(f'#line 1 "{source}"\n{source.read_text()}')


def build_library(lib: Path, args: list[str]) -> Path:
    """Compile a shared library. args: its defines, include paths and sources, all paths absolute."""
    cxx = compiler()
    if cxx is None:
        raise RuntimeError("no C++ compiler")
    # Clang writes the coverage notes to the working directory: one of its own for each library
    work = lib.with_suffix(".build")
    work.mkdir()
    cmd = [
        cxx,
        "-std=gnu++20",
        *optimization_flags(),
        "-Wall",
        "-Werror",
        "-shared",
        "-fPIC",
        *args,
        "-o",
        str(lib),
    ]
    result = subprocess.run(cmd, capture_output=True, text=True, check=False, cwd=work)
    if result.returncode:
        raise RuntimeError(f"building {lib.stem} failed:\n{result.stderr}")
    return lib
