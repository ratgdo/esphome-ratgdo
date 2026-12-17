"""Python side of the DoorControl host tests: builds harness.cpp and drives it through ctypes."""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess

ROOT = Path(__file__).resolve().parents[2]
COMPONENT = ROOT / "components" / "ratgdo"
HERE = Path(__file__).resolve().parent

STATES = ["UNKNOWN", "OPEN", "CLOSED", "STOPPED", "OPENING", "CLOSING"]
STATE = {name: i for i, name in enumerate(STATES)}

# Build variants: the switches a board YAML selects
VARIANTS = {
    "drycontact_enc": ["-DPROTOCOL_DRYCONTACT", "-DRATGDO_USE_ENCODER"],
    "drycontact_enc_delay": [
        "-DPROTOCOL_DRYCONTACT",
        "-DRATGDO_USE_ENCODER",
        "-DRATGDO_USE_CLOSING_DELAY",
    ],
    "secplus2_enc": ["-DPROTOCOL_SECPLUSV2", "-DRATGDO_USE_ENCODER"],
    "secplus2": ["-DPROTOCOL_SECPLUSV2"],
}

ENCODER_STOPPED = 104  # TIMEOUT_ENCODER_STOPPED in harness.cpp


def compiler() -> str | None:
    """Return a C++ compiler, or None when the machine has none."""
    for name in ("c++", "g++", "clang++"):
        if path := shutil.which(name):
            return path
    return None


def build(variant: str, out_dir: Path) -> Path:
    """Compile harness.cpp for one variant into a shared library."""
    cxx = compiler()
    if cxx is None:
        raise RuntimeError("no C++ compiler")
    lib = out_dir / f"door_control_{variant}.so"
    cmd = [
        cxx,
        "-std=gnu++20",
        "-O1",
        "-g",
        "-Wall",
        "-Werror",
        "-shared",
        "-fPIC",
        *VARIANTS[variant],
        f"-I{HERE / 'stubs'}",
        f"-I{COMPONENT}",
        str(HERE / "harness.cpp"),
        str(COMPONENT / "ratgdo_state.cpp"),
        "-o",
        str(lib),
    ]
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    return lib


def load(lib_path: Path) -> ctypes.CDLL:
    """Load a built harness and declare its C API."""
    lib = ctypes.CDLL(str(lib_path))
    h = ctypes.c_void_p
    sigs = {
        "dc_new": ([], h),
        "dc_free": ([h], None),
        "dc_events": ([], ctypes.c_char_p),
        "dc_now": ([], ctypes.c_uint32),
        "dc_advance": ([h, ctypes.c_uint32], None),
        "dc_timer_pending": ([h, ctypes.c_uint32], ctypes.c_int),
        "dc_state": ([h], ctypes.c_int),
        "dc_position": ([h], ctypes.c_float),
        "dc_set_state": ([h, ctypes.c_int], None),
        "dc_set_position": ([h, ctypes.c_float], None),
        "dc_set_durations": ([h, ctypes.c_float, ctypes.c_float], None),
        "dc_set_closing_delay": ([h, ctypes.c_uint32], None),
        "dc_set_obstruction_detected": ([h, ctypes.c_int], None),
        "dc_duration": ([h, ctypes.c_int], ctypes.c_float),
        "dc_open": ([h], None),
        "dc_close": ([h], None),
        "dc_stop": ([h], None),
        "dc_toggle": ([h], None),
        "dc_move_to_position": ([h, ctypes.c_float], None),
        "dc_received": ([h, ctypes.c_int], None),
    }
    encoder = {
        "dc_load_calibration": ([h] + [ctypes.c_int] * 5, None),
        "dc_set_reverse": ([h, ctypes.c_int], None),
        "dc_reverse": ([h], ctypes.c_int),
        "dc_step": ([h, ctypes.c_int], None),
        "dc_recalculate": ([h], None),
        "dc_reset_calibration": ([h], None),
        "dc_enc_min": ([h], ctypes.c_int),
        "dc_enc_max": ([h], ctypes.c_int),
        "dc_enc_last": ([h], ctypes.c_int),
        "dc_enc_min_cal": ([h], ctypes.c_int),
        "dc_enc_max_cal": ([h], ctypes.c_int),
        "dc_manually_operated": ([h], ctypes.c_int),
    }
    for table in (sigs, encoder):
        for name, (args, res) in table.items():
            fn = getattr(lib, name, None)
            if fn is None:
                continue
            fn.argtypes = args
            fn.restype = res
    return lib


@dataclass
class Event:
    """One line of what the code did: a state, an action sent, a log line, a timer, a save."""

    t: int
    kind: str
    text: str

    def __str__(self) -> str:
        return f"{self.t} {self.kind} {self.text}"


class Door:
    """One DoorControl instance with simulated time.

    Every state published, door action sent, log line, timer fired and calibration saved is
    recorded as an Event; mark() and since() select the events after a point in the test.
    """

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.h = lib.dc_new()
        self.events: list[Event] = []

    def close_handle(self) -> None:
        self.lib.dc_free(self.h)

    def _collect(self) -> None:
        for line in self.lib.dc_events().decode().splitlines():
            t, kind, text = (line.split(" ", 2) + [""])[:3]
            self.events.append(Event(int(t), kind, text))

    # setup
    def calibrated(self, closed: int = 0, opened: int = 100, at: int = 0) -> Door:
        """Boot with a full saved calibration and the count at `at`, as sync() restores it."""
        self.lib.dc_load_calibration(self.h, closed, opened, at, 1, 1)
        self.lib.dc_recalculate(self.h)
        self._collect()
        self.events.clear()
        return self

    def load(
        self, minimum: int, maximum: int, last: int, min_cal: bool, max_cal: bool
    ) -> Door:
        self.lib.dc_load_calibration(
            self.h, minimum, maximum, last, int(min_cal), int(max_cal)
        )
        return self

    def set_state(self, state: str) -> Door:
        self.lib.dc_set_state(self.h, STATE[state])
        return self

    def durations(self, opening: float, closing: float) -> Door:
        self.lib.dc_set_durations(self.h, opening, closing)
        self._collect()
        self.events.clear()
        return self

    # inputs
    def wait(self, ms: int) -> Door:
        self.lib.dc_advance(self.h, ms)
        self._collect()
        return self

    def steps(self, n: int, direction: int, gap: int = 300) -> Door:
        """n encoder steps (+1 open, -1 close), `gap` ms apart, starting now."""
        for i in range(n):
            if i:
                self.wait(gap)
            self.lib.dc_step(self.h, direction)
            self._collect()
        return self

    def open(self) -> Door:
        self.lib.dc_open(self.h)
        self._collect()
        return self

    def close(self) -> Door:
        self.lib.dc_close(self.h)
        self._collect()
        return self

    def stop(self) -> Door:
        self.lib.dc_stop(self.h)
        self._collect()
        return self

    def toggle(self) -> Door:
        self.lib.dc_toggle(self.h)
        self._collect()
        return self

    def position(self, value: float) -> Door:
        self.lib.dc_move_to_position(self.h, value)
        self._collect()
        return self

    def received(self, state: str) -> Door:
        self.lib.dc_received(self.h, STATE[state])
        self._collect()
        return self

    # outputs
    @property
    def state(self) -> str:
        return STATES[self.lib.dc_state(self.h)]

    @property
    def door_position(self) -> float:
        return round(self.lib.dc_position(self.h), 3)

    @property
    def calibration(self) -> tuple[int, int, int, bool, bool]:
        lib, h = self.lib, self.h
        return (
            lib.dc_enc_min(h),
            lib.dc_enc_max(h),
            lib.dc_enc_last(h),
            bool(lib.dc_enc_min_cal(h)),
            bool(lib.dc_enc_max_cal(h)),
        )

    @property
    def now(self) -> int:
        return self.lib.dc_now()

    def mark(self) -> int:
        return len(self.events)

    def since(self, mark: int = 0, kind: str | None = None) -> list[Event]:
        return [e for e in self.events[mark:] if kind is None or e.kind == kind]

    def actions(self, mark: int = 0) -> list[str]:
        return [e.text for e in self.since(mark, "action")]

    def states(self, mark: int = 0) -> list[str]:
        return [e.text for e in self.since(mark, "state")]

    def logs(self, needle: str, mark: int = 0) -> list[Event]:
        return [e for e in self.since(mark, "log") if needle in e.text]

    def trace(self, mark: int = 0) -> str:
        """The events as text, for assertion messages."""
        return "\n".join(str(e) for e in self.since(mark))
