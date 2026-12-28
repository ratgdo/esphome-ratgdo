"""Builds the firmware ESPHome generates for a config, for the host, and runs it in simulated time.

The config validation, the generated main.cpp, ESPHome's core and entities, and the component are
real. The clock and the sleep (clock.cpp), the pins (gpio.cpp), the UART driver (ratgdo_uart.h) and
the components in components/ are the tests' own.
"""

from __future__ import annotations

import _ctypes
from collections.abc import Iterator, Sequence
import contextlib
import ctypes
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
from typing import Self

from esphome.git import run_git_command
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


LINE_PIN = 2  # what ratgdo receives; high while another device sends
OBST_PIN = 3  # the beam sensor: pulses while clear, high when blocked, low asleep


def secplus_yaml(protocol: str, more: str = "") -> str:
    """A Security+ board, with more after the options of ratgdo:. It ends inside binary_sensor:, where a
    test can add more."""
    return f"""
ratgdo:
  id: hub
  protocol: {protocol}
  output_gdo_pin: 1
  input_gdo_pin: {LINE_PIN}
  input_obst_pin: {OBST_PIN}
  on_sync_failed:
    - binary_sensor.template.publish:
        id: sync_failed
        state: true
{more}light:
  - platform: ratgdo
    name: Light
    restore_mode: ALWAYS_ON
    on_turn_on:
      - binary_sensor.template.publish: {{id: light_went_off, state: false}}
    on_turn_off:
      - binary_sensor.template.publish: {{id: light_went_off, state: true}}
lock:
  - {{platform: ratgdo, name: Lock}}
button:
  - {{platform: ratgdo, type: query_status, name: Ask for the status}}
  - {{platform: ratgdo, type: sync, name: Sync}}
  - {{platform: ratgdo, type: toggle_door, name: Toggle}}
binary_sensor:
  - platform: template
    id: sync_failed
    name: Sync failed
  - {{platform: template, id: light_went_off, name: Light went off}}
  - {{platform: ratgdo, type: motion, name: Motion}}
  - {{platform: ratgdo, type: obstruction, name: Obstruction}}
  - {{platform: ratgdo, type: button, name: Button}}
"""


# Options of ratgdo: can follow
HUB_YAML = f"""
ratgdo:
  id: hub
  output_gdo_pin: 1
  input_gdo_pin: {LINE_PIN}
  input_obst_pin: {OBST_PIN}
"""

# Its readings come from Board.distance(), for a test whose .cpp includes distance.h
DISTANCE_YAML = """\
sensor:
  - platform: vl53l4cx
    id: tof
  - platform: ratgdo
    type: distance
    distance_sensor_id: tof
    name: Distance
"""

PIN_A, PIN_B = 7, 8
# Follows the options of ratgdo:
ENCODER_YAML = f"""\
  encoder_pin_a: {PIN_A}
  encoder_pin_b: {PIN_B}
  encoder_sensor: encoder
sensor:
  - {{platform: ratgdo, id: encoder, type: encoder, name: Encoder}}
"""


# The host platform's own clock, pins, sleep and main()
REPLACED = (
    "components/host/hal.cpp",
    "components/host/gpio.cpp",
    "components/host/core.cpp",
    "wake/wake_host.cpp",
)


def generate(yaml: str, out: Path) -> tuple[Path, list[str], list[str]]:
    """Have ESPHome write the C++ for BASE_YAML plus yaml; return its source folder, the build flags
    and the repositories of the libraries."""
    config = out / "test.yaml"
    config.write_text(BASE_YAML + yaml)
    data = out / ".esphome"
    needs = out / "needs.json"
    result = subprocess.run(
        [sys.executable, str(HERE / "generate.py"), str(config), str(needs)],
        capture_output=True,
        text=True,
        check=False,
        env={**os.environ, "ESPHOME_DATA_DIR": str(data)},
    )
    if result.returncode:
        raise RuntimeError(
            f"generating the code failed:\n{result.stdout}{result.stderr}"
        )
    build = json.loads(needs.read_text())
    return data / "build" / "test" / "src", build["flags"], build["libraries"]


def fetch_library(repository: str) -> Path:
    """The sources of a library, given as url#commit. Fetched once, into pytest's cache folder, which
    git ignores."""
    url, commit = repository.split("#")
    library = COMPONENT.parents[1] / ".pytest_cache" / f"{Path(url).name}-{commit}"
    if not library.exists():
        library.parent.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=library.parent) as folder:
            fetched = Path(folder) / "library"
            fetched.mkdir()
            run_git_command(["git", "init", "-q"], cwd=fetched)
            run_git_command(
                ["git", "fetch", "-q", "--depth", "1", url, commit],
                cwd=fetched,
                network=True,
            )
            run_git_command(["git", "checkout", "-q", "FETCH_HEAD"], cwd=fetched)
            try:
                fetched.rename(library)
            except OSError:
                if not library.exists():  # else another test process was first
                    raise
    return library / "src"


def build_firmware(yaml: str, driver: Path, out: Path) -> Path:
    """Compile the firmware with driver, the test's own C++ source, into a shared library."""
    require_compiler()
    src, flags, repositories = generate(yaml, out)
    component = src / "esphome" / "components" / "ratgdo"
    for copy in component.rglob("*.*"):
        if copy.suffix in (".h", ".cpp"):
            copy_source(COMPONENT / copy.relative_to(component), copy)
    copy_source(HERE / "ratgdo_uart.h", component / "ratgdo_uart.h")
    libraries = [fetch_library(repository) for repository in repositories]
    sources = [
        path
        for path in src.rglob("*.cpp")
        if path != src / "main.cpp" and not path.as_posix().endswith(REPLACED)
    ]
    objects = build_objects(
        out / "objects",
        [*flags, *(f"-I{path}" for path in (src, HERE, *libraries))],
        [
            *sources,
            *(source for library in libraries for source in library.glob("*.c")),
            HERE / "clock.cpp",
            HERE / "gpio.cpp",
            driver,
        ],
    )
    return build_library(out / "firmware.so", [str(path) for path in objects])


@contextlib.contextmanager
def boot(
    library: Path, saved: Path, *, high: Sequence[int] = ()
) -> Iterator[ctypes.CDLL]:
    """Start the firmware as after a power-up, with what an earlier start saved to the folder saved
    and the pins in high at that level.
    The generated code keeps its state in globals, so the library is unloaded at the end: nothing may
    call the firmware after that."""
    with pytest.MonkeyPatch.context() as env:
        env.setenv("ESPHOME_PREFDIR", str(saved))
        firmware = ctypes.CDLL(str(library))
        try:
            firmware.fw_run.argtypes = [ctypes.c_uint32]
            firmware.fw_run.restype = ctypes.c_uint32
            firmware.fw_state.argtypes = [
                ctypes.c_char_p,
                ctypes.POINTER(ctypes.c_float),
            ]
            firmware.fw_state.restype = ctypes.c_bool
            firmware.fw_command.argtypes = [ctypes.c_char_p, ctypes.c_float]
            firmware.fw_command.restype = ctypes.c_bool
            firmware.fw_text.argtypes = [ctypes.c_char_p]
            firmware.fw_text.restype = ctypes.c_char_p
            firmware.fw_receive.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
            firmware.fw_sent.argtypes = [ctypes.c_char_p, ctypes.c_size_t]
            firmware.fw_sent.restype = ctypes.c_size_t
            firmware.fw_pin.restype = ctypes.c_bool
            firmware.fw_setup.restype = ctypes.c_bool
            firmware.fw_line_released.restype = ctypes.c_bool
            for pin in high:
                firmware.fw_set_pin(pin, 1)
            if not firmware.fw_setup():
                raise RuntimeError("the library of an earlier boot is still loaded")
            yield firmware
        finally:
            _ctypes.dlclose(firmware._handle)


def replace_saved(saved: Path, old: float, new: float) -> None:
    """Change a number an earlier start saved to the folder saved."""
    (prefs,) = saved.glob("*.prefs")
    data = prefs.read_bytes()
    before, after = struct.pack("<f", old), struct.pack("<f", new)
    if data.count(before) != 1:
        raise RuntimeError(f"{old} is saved {data.count(before)} times")
    prefs.write_bytes(data.replace(before, after))


MINUTE_MS = 60_000
SAVED_MS = MINUTE_MS  # ESPHome writes what changed to flash once a minute

UNKNOWN, OPEN, CLOSED, STOPPED, OPENING, CLOSING = range(6)  # door_state()


class Board:
    """The booted firmware, with its entities by their names."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        self.firmware = firmware

    def wait(self, ms: int) -> Self:
        self.firmware.fw_run(ms)
        return self

    def shown(self, name: str) -> float | None:
        """The state of an entity, None while it has none: 0 or 1 for what is on or off, the
        option's index for a select, the position for a cover."""
        value = ctypes.c_float()
        if not self.firmware.fw_state(name.encode(), ctypes.byref(value)):
            raise RuntimeError(f"no entity called {name} shows a number")
        return None if math.isnan(value.value) else value.value

    def text(self, name: str) -> str:
        """What a text sensor shows."""
        shown = self.firmware.fw_text(name.encode())
        if shown is None:
            raise RuntimeError(f"no text sensor called {name}")
        return shown.decode()

    def command(self, name: str, value: float = 1) -> Self:
        """What a user does to an entity: 1 also presses a button."""
        if not self.firmware.fw_command(name.encode(), value):
            raise RuntimeError(f"no entity called {name} takes commands")
        return self

    def pin(self, number: int) -> bool:
        """The level of an output."""
        return self.firmware.fw_pin(number)

    def distance(self, meters: float) -> Self:
        """A reading of the distance sensor in DISTANCE_YAML."""
        self.firmware.vehicle_distance(ctypes.c_float(meters))
        return self

    def steps(self, gaps: Sequence[int], *, up: bool) -> Self:
        """One step of the encoder after each of the gaps. Which pin leads tells the direction."""
        first, second = (PIN_A, PIN_B) if up else (PIN_B, PIN_A)
        for gap in gaps:
            self.wait(gap)
            for pin, level in ((first, 1), (second, 1), (first, 0), (second, 0)):
                self.firmware.fw_set_pin(pin, level)
        return self


class Line(Board):
    """The wire between the opener and ratgdo. The openers of the tests derive from it."""

    def __init__(self, firmware: ctypes.CDLL) -> None:
        super().__init__(firmware)
        self.now = 0  # ms since the opener is on the line

    def heard(self, data: bytes) -> None:
        """What ratgdo sent, just now."""
        raise NotImplementedError

    def put(self, data: bytes) -> None:
        """Bytes to ratgdo, one after another at the baud rate, behind those still on the line."""
        self.firmware.fw_receive(data, len(data))

    def wait(self, ms: int) -> Self:
        end = self.now + ms
        data = ctypes.create_string_buffer(256)
        while self.now < end:
            self.now += self.firmware.fw_run(1)
            if length := self.firmware.fw_sent(data, len(data)):
                self.heard(data.raw[:length])
        return self
