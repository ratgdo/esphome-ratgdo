"""Compiles the component's C++ for the host, for the tests that drive it through ctypes."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import functools
import os
from pathlib import Path
import shutil
import subprocess

import pytest

COMPONENT = Path(__file__).resolve().parents[1] / "components" / "ratgdo"

# Set to 1 to have the builds record which lines the tests run, for gcovr
COVERAGE_ENV = "RATGDO_COVERAGE"

# What each compiler gets, copied before the first test. pytest sets and removes a variable for every test,
# and on Linux a program that a thread starts from the live environment just then fails with "Bad address"
ENVIRONMENT = dict(os.environ)


def compiler() -> str | None:
    """Return the C++ compiler CXX names, else the first one found, or None without one."""
    if name := os.environ.get("CXX"):
        return shutil.which(name)
    for name in ("c++", "g++", "clang++"):
        if path := shutil.which(name):
            return path
    return None


def require_compiler() -> None:
    """Skip the test without a compiler. In CI a lost toolchain must fail, not quietly skip."""
    if compiler() is None:
        if os.environ.get("CI"):
            pytest.fail("no C++ compiler in CI")
        pytest.skip("no C++ compiler")


def optimization_flags() -> list[str]:
    """Without optimization every line keeps code of its own, so none is counted as another's. Without
    exceptions, as on the boards: Clang counts a branch for each call that could throw."""
    if os.environ.get(COVERAGE_ENV) == "1":
        return ["-O0", "--coverage", "-fno-exceptions"]
    return ["-O1"]


def copy_source(source: Path, target: Path) -> None:
    """Copy a file of the component for a harness that builds it next to a stub hub. Errors and the
    coverage name the original."""
    target.parent.mkdir(parents=True, exist_ok=True)
    text = source.read_text(encoding="utf-8")
    target.write_text(f'#line 1 "{source}"\n{text}', encoding="utf-8")


@functools.cache
def separate_statics() -> list[str]:
    """GCC on Linux shares the statics of inline functions between all libraries loaded; Clang does not
    know the flag that ends it."""
    version = subprocess.run(
        [compiler(), "--version"], capture_output=True, text=True, check=True
    )
    return [] if "clang" in version.stdout else ["-fno-gnu-unique"]


def _compile(args: list[str], work: Path, what: str) -> None:
    cxx = compiler()
    if cxx is None:
        raise RuntimeError("no C++ compiler")
    cmd = [cxx, "-std=gnu++20", *optimization_flags(), "-fPIC", *args]
    result = subprocess.run(
        cmd, capture_output=True, text=True, check=False, cwd=work, env=ENVIRONMENT
    )
    if result.returncode:
        raise RuntimeError(f"building {what} failed:\n{result.stderr}")


def build_objects(out: Path, args: list[str], sources: list[Path]) -> list[Path]:
    """Compile each source on its own, several at a time, for build_library() to link."""
    out.mkdir()
    args = [*args, *separate_statics(), "-c"]
    objects = [out / f"{i}_{source.stem}.o" for i, source in enumerate(sources)]
    with ThreadPoolExecutor(max_workers=os.cpu_count()) as pool:
        for build in [
            pool.submit(
                _compile, [*args, str(source), "-o", str(obj)], out, source.name
            )
            for source, obj in zip(sources, objects, strict=True)
        ]:
            build.result()
    return objects


def build_library(lib: Path, args: list[str]) -> Path:
    """Build a shared library. args: its defines, include paths, sources and objects, all paths absolute.
    Each source is compiled on its own, which ccache needs, and one at a time: the tests already build
    several libraries at once."""
    # Clang writes the coverage notes to the working directory: one of its own for each library
    work = lib.with_suffix(".build")
    work.mkdir()
    sources = [arg for arg in args if arg.endswith(".cpp")]
    objects = [arg for arg in args if arg.endswith(".o")]
    flags = [arg for arg in args if arg not in sources and arg not in objects]
    for i, source in enumerate(sources):
        obj = str(work / f"{i}_{Path(source).stem}.o")
        _compile(["-Wall", "-Werror", *flags, "-c", source, "-o", obj], work, source)
        objects.append(obj)
    _compile(["-shared", *objects, "-o", str(lib)], work, lib.stem)
    return lib
