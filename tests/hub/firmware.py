"""Builds the firmware ESPHome generates for a config, for the host, and runs it in simulated time.

The config validation, the generated main.cpp, ESPHome's core and entities, and the component are
real. The clock and the sleep (clock.cpp) and the components in components/ are the tests' own.
"""

from __future__ import annotations

from collections.abc import Iterator
import contextlib
import ctypes
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

import pytest

from tests.host_build import (
    COMPONENT,
    build_library,
    build_objects,
    copy_source,
    require_compiler,
)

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
    data = out / ".esphome"
    result = subprocess.run(
        [sys.executable, "-m", "esphome", "compile", "--only-generate", str(config)],
        capture_output=True,
        text=True,
        check=False,
        env={**os.environ, "ESPHOME_DATA_DIR": str(data)},
    )
    if result.returncode:
        raise RuntimeError(
            f"generating the code failed:\n{result.stdout}{result.stderr}"
        )
    return data / "build" / "test" / "src"


def build_firmware(yaml: str, driver: Path, out: Path) -> Path:
    """Compile the firmware with driver, the test's own C++ source, into a shared library. The yaml
    names the hub's protocol."""
    require_compiler()
    protocol = re.search(r"^  protocol: (\w+)$", yaml, re.MULTILINE)[1].upper()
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
def boot(library: Path, saved: Path) -> Iterator[ctypes.CDLL]:
    """Start the firmware as after a power-up, with what an earlier start saved to the folder saved.
    The generated code keeps its state in globals, so each start loads a copy of the library of its
    own: the loader returns the one it has for a path it knows."""
    copy = Path(tempfile.mkdtemp(dir=saved)) / library.name
    shutil.copyfile(library, copy)
    with pytest.MonkeyPatch.context() as env:
        env.setenv("ESPHOME_PREFDIR", str(saved))
        firmware = ctypes.CDLL(str(copy))
        firmware.fw_run.argtypes = [ctypes.c_uint32]
        firmware.fw_setup()
        yield firmware
