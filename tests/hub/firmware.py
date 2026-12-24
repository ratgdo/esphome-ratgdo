"""Builds the firmware ESPHome generates for a config, for the host, and runs it in simulated time.

Everything is real: the config validation, the generated main.cpp, ESPHome's core and entities, and
the component. Only the clock and the sleep are the tests' own (clock.cpp).
"""

from __future__ import annotations

from collections.abc import Iterator
import contextlib
import ctypes
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

from tests.host_build import COMPONENT, build_library, build_objects, copy_source

HERE = Path(__file__).resolve().parent

BASE_YAML = f"""
esphome:
  name: test
host:
logger:
external_components:
  - source:
      type: local
      path: {COMPONENT.parent}
  - source:
      type: local
      path: {HERE / "components"}
"""

# The host platform's own clock, sleep and main()
REPLACED = ("components/host/hal.cpp", "components/host/core.cpp", "wake/wake_host.cpp")


def generate(yaml: str, out: Path) -> Path:
    """Have ESPHome write the C++ for BASE_YAML plus yaml; return its source folder."""
    config = out / "test.yaml"
    config.write_text(BASE_YAML + yaml)
    result = subprocess.run(
        [sys.executable, "-m", "esphome", "compile", "--only-generate", str(config)],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode:
        raise RuntimeError(f"generating the code failed:\n{result.stdout}")
    return out / ".esphome" / "build" / "test" / "src"


def build_firmware(yaml: str, protocol: str, driver: Path, out: Path) -> Path:
    """Compile the firmware with driver, the test's own C++ source, into a shared library."""
    src = generate(yaml, out)
    for copy in (src / "esphome" / "components" / "ratgdo").rglob("*.*"):
        if copy.suffix in (".h", ".cpp"):
            relative = copy.relative_to(src / "esphome" / "components" / "ratgdo")
            copy_source(COMPONENT / relative, copy)
    sources = [
        path
        for path in src.rglob("*.cpp")
        if path != src / "main.cpp" and not path.as_posix().endswith(REPLACED)
    ]
    objects = build_objects(
        out / "objects",
        ["-DUSE_HOST", f"-DPROTOCOL_{protocol}", f"-I{src}", f"-I{HERE}"],
        [*sources, HERE / "clock.cpp", driver],
    )
    return build_library(out / "firmware.so", [str(path) for path in objects])


@contextlib.contextmanager
def boot(library: Path, out: Path) -> Iterator[ctypes.CDLL]:
    """Start the firmware as after a power-up with nothing saved. The generated code keeps its state in
    globals, so each start loads a copy of the library, which the loader takes for another one."""
    copy = out / "booted.so"
    shutil.copyfile(library, copy)
    with pytest.MonkeyPatch.context() as env:
        env.setitem(os.environ, "ESPHOME_PREFDIR", str(out))
        firmware = ctypes.CDLL(str(copy))
        firmware.fw_run.argtypes = [ctypes.c_uint32]
        firmware.fw_setup()
        yield firmware
