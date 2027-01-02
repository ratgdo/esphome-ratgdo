"""Python side of the DoorControl host tests: builds harness.cpp and drives it through ctypes."""

from __future__ import annotations

from collections.abc import Callable, Iterable
import ctypes
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import threading
from typing import NamedTuple, Self

import esphome
import pytest

from components.ratgdo import TTC_LIMIT_MINUTES
from tests.host_build import COMPONENT, build_library

HERE = Path(__file__).resolve().parent
# The installed esphome package's core files the tests build with
ESPHOME_CORE = Path(esphome.__file__).resolve().parent / "core"
ESPHOME_REAL = ("progmem.h", "time.h", "time_utc.h", "time.cpp")

# Build variants: the switches a board YAML selects
DRYCONTACT_ENC = ["-DPROTOCOL_DRYCONTACT", "-DRATGDO_USE_ENCODER"]
# What the hub's codegen defines for Security+ 2.0, for ttc_limit_options.h
SECPLUS2_DEFINES = [
    f"-DRATGDO_TTC_LIMIT_MINUTES={{{', '.join(map(str, TTC_LIMIT_MINUTES))}}}",
    f"-DRATGDO_TTC_LIMIT_OPTION_COUNT={len(TTC_LIMIT_MINUTES)}",
]

VARIANTS = {
    "drycontact_enc": DRYCONTACT_ENC,
    "drycontact_enc_delay": [*DRYCONTACT_ENC, "-DRATGDO_USE_CLOSING_DELAY"],
    # As on an ESP8266, which releases the line in a hang
    "drycontact": ["-DPROTOCOL_DRYCONTACT", "-DRATGDO_USE_LINE_RELEASE"],
    "drycontact_delay": ["-DPROTOCOL_DRYCONTACT", "-DRATGDO_USE_CLOSING_DELAY"],
    "secplus2_enc": ["-DPROTOCOL_SECPLUSV2", "-DRATGDO_USE_ENCODER"],
    "secplus2": ["-DPROTOCOL_SECPLUSV2"],
    # No entity shows the auto close limit or countdown (the select shows the limit)
    "secplus2_no_ttc_values": [
        "-DPROTOCOL_SECPLUSV2",
        "-DRATGDO_TTC_LIMIT_OBSERVED=0",
        "-DRATGDO_TTC_COUNTDOWN_OBSERVED=0",
        "-DRATGDO_BATTERY_STATE_OBSERVED=0",
    ],
    "secplus2_delay": ["-DPROTOCOL_SECPLUSV2", "-DRATGDO_USE_CLOSING_DELAY"],
    "secplus2_enc_delay": [
        "-DPROTOCOL_SECPLUSV2",
        "-DRATGDO_USE_ENCODER",
        "-DRATGDO_USE_CLOSING_DELAY",
    ],
    "secplus1": ["-DPROTOCOL_SECPLUSV1"],
    "secplus1_enc": ["-DPROTOCOL_SECPLUSV1", "-DRATGDO_USE_ENCODER"],
    "secplus1_delay": ["-DPROTOCOL_SECPLUSV1", "-DRATGDO_USE_CLOSING_DELAY"],
    "secplus1_enc_delay": [
        "-DPROTOCOL_SECPLUSV1",
        "-DRATGDO_USE_ENCODER",
        "-DRATGDO_USE_CLOSING_DELAY",
    ],
    # Reading as on an ESP8266, whose reader drops the echo of the presses ratgdo sends
    "secplus1_echo": ["-DPROTOCOL_SECPLUSV1", "-DECHO_HANDLING"],
    "secplus1_forced": ["-DPROTOCOL_SECPLUSV1", "-DRATGDO_FORCE_WALL_PANEL_EMULATION"],
    "secplus1_never": ["-DPROTOCOL_SECPLUSV1", "-DRATGDO_NO_WALL_PANEL_EMULATION"],
}

# The bytes ratgdo sends as an emulated Security+ 1.0 wall panel: a startup burst, then the polls repeated
EMULATION_BURST = (
    ["35"] * 4 + ["33", "33", "53", "53", "38"] + ["3A"] * 3 + ["39", "38", "3A"]
)
EMULATION_POLLS = ["38", "3A", "39"]

# The other Security+ 1.0 bytes: the wall panel's buttons and polls, and the light in the opener's answer
DOOR_PRESS, DOOR_RELEASE = 0x30, 0x31
LIGHT_PRESS, LIGHT_RELEASE = 0x32, 0x33
QUERY_OTHER_STATUS = 0x3A
LIGHT_ON = 0x04

# QUERY_DOOR_STATUS responses from a Security+ 1.0 opener (Secplus1Door::door_status_received_)
SECPLUS1_STATUS = {
    "STOPPED": 0x00,
    "OPENING": 0x01,
    "OPEN": 0x02,
    "CLOSING": 0x04,
    "CLOSED": 0x05,
}

# Only present in builds with the matching switch
CLOSING_DELAY_ONLY = {"dc_set_closing_delay"}
ECHO_ONLY = {"dc_sp1_expect_echo"}
SECPLUS_ONLY = {
    "et_direction_new",
    "et_direction_reported",
    "dc_uart_rx",
    "dc_uart_unread",
    "dc_read_command",
    "dc_light",
    "dc_lock",
}
SECPLUS1_ONLY = {
    "dc_sp1_status",
    "dc_sp1_set_0x37_panel",
    "dc_sp1_opener_fresh_ms",
    "dc_sp1_door_moving",
    "dc_sp1_rx",
    "dc_sp1_start_wall_panel_search",
    "dc_sp1_emulating",
    "dc_sp1_to_command_type",
    "dc_sp1_light_state",
    "dc_sp1_lock_state",
    "dc_sp1_enqueue",
    "dc_sp1_run",
    "dc_sp1_run_ticking",
}
SECPLUS2_ONLY = {
    "dc_sp2_status",
    "dc_sp2_buffer_status",
    "dc_sp2_line_busy",
    "dc_set_clock",
    "dc_ttc_countdown_shown",
    "dc_sp2_rx_flood",
    "dc_sp2_transmit",
    "dc_sp2_query_status",
    "dc_sp2_command",
    "dc_sp2_arrive",
    "dc_sp2_close_with_warning",
    "dc_sp2_ttc_hold",
    "dc_sp2_ttc_set_limit_option",
    "dc_ttc_limit_option_count",
    "dc_ttc_limit_option_seconds",
    "dc_sp2_sync_ttc",
    "dc_sp2_sync_pass",
    "dc_sp2_sync_start",
    "dc_sp2_clear_paired",
    "dc_sp2_learn",
    "dc_sp2_advance_code",
    "dc_sp2_openings",
    "dc_sp2_paired",
    "dc_sp2_counts",
    "dc_cq_add",
    "dc_cq_cancel_door",
    "dc_cq_size",
    "dc_cq_pop",
    "dc_cq_dump",
    "dc_sp2_to_command_type",
}
DRYCONTACT_ONLY = {
    "et_intend",
    "et_intended",
    "et_intent_sent",
    "et_intent_called_off",
    "et_last_opening",
    "dc_dry_open_limit",
    "dc_dry_close_limit",
    "dc_dry_sync",
    "dc_dry_wall_button",
    "dc_dry_discrete_pins",
    "dc_dry_stop_reverses_while_closing",
    "dc_dry_beam_break",
    "dc_dry_line_release_armed",
}
ENCODER_ONLY = {
    "de_sync",
    "dc_load_calibration",
    "de_set_encoder_sensor",
    "de_setup_encoder_sensor",
    "pr_new_flash",
    "pr_reboot",
    "pr_setup_complete",
    "pr_loads",
    "pr_words_taken",
    "pr_word",
    "pr_other_value",
    "pr_save_other_value",
    "dc_set_reverse",
    "dc_reverse",
    "dc_step",
    "dc_recalculate",
    "dc_reset_calibration",
    "dc_enc_min",
    "dc_enc_max",
    "dc_enc_last",
    "dc_enc_min_cal",
    "dc_enc_max_cal",
    "dc_manually_operated",
    "de_take_stop_sent",
    "de_take_position_stop",
    "de_sensor_shown",
    "de_wire",
    "ei_new",
    "ei_free",
    "ei_setup",
    "ei_pins",
    "ei_take_steps",
    "et_new",
    "et_free",
    "et_set_reverse",
    "et_step",
    "et_end_move",
    "et_moving",
    "et_moving_at",
    "et_steady",
    "et_opening",
    "et_stopped_wait_ms",
    "et_add",
    "et_learn_end",
    "et_end_known",
    "et_ends_known",
    "et_calibrated",
    "et_outside_ends",
    "et_past_end",
    "et_end_here",
    "et_position",
    "et_moving_position",
    "et_reset",
    "et_forget_move",
    "et_load",
    "et_settings",
    "et_moving_steadily_at",
    "et_rest_at",
    "et_steps_from_rest",
    "et_stop_sent",
    "et_take_stop_sent",
    "et_position_stop_sent",
    "et_position_stop_called_off",
    "et_take_position_stop",
    "et_take_first_update",
    "et_intend",
    "et_intended",
    "et_intent_sent",
    "et_intent_called_off",
    "et_last_opening",
    "et_direction_new",
    "et_direction_reported",
}


_REAL_HEADERS_LOCK = threading.Lock()


def real_headers(out_dir: Path) -> Path:
    """The ESPHOME_REAL headers, copied once so parallel builds never read a half-written one."""
    real = out_dir / "esphome_real"
    core = real / "esphome" / "core"
    with _REAL_HEADERS_LOCK:
        if not (core / ESPHOME_REAL[-1]).exists():
            core.mkdir(parents=True, exist_ok=True)
            for name in ESPHOME_REAL:
                shutil.copyfile(ESPHOME_CORE / name, core / name)
    return real


def build(variant: str, out_dir: Path) -> Path:
    """Compile harness.cpp for one variant into a shared library."""
    real = real_headers(out_dir)
    return build_library(
        out_dir / f"door_control_{variant}.so",
        [
            *VARIANTS[variant],
            f"-I{HERE / 'stubs'}",
            *SECPLUS2_DEFINES,
            # time.cpp's own "hal.h" and "helpers.h": the stubs
            f"-iquote{HERE / 'stubs' / 'esphome' / 'core'}",
            f"-I{COMPONENT}",
            f"-I{real}",
            str(HERE / "harness.cpp"),
            str(HERE / "contract_checks.cpp"),
            str(COMPONENT / "encoder_input.cpp"),
            str(COMPONENT / "obstruction_input.cpp"),
            *(
                [str(COMPONENT / "hub_secplus2.cpp")]
                if "-DPROTOCOL_SECPLUSV2" in VARIANTS[variant]
                else []
            ),
            str(COMPONENT / "ttc_limit_options.cpp"),
            str(COMPONENT / "text_sensor" / "ttc_close_at.cpp"),
            str(real / "esphome" / "core" / "time.cpp"),
        ],
    )


def load(lib_path: Path, variant: str) -> ctypes.CDLL:
    """Load a built harness and declare its C API; every symbol its switches enable must exist."""
    lib = ctypes.CDLL(str(lib_path))
    h = ctypes.c_void_p
    sigs = {
        "dc_new": ([], h),
        "dc_free": ([h], None),
        "dc_events": ([], ctypes.c_char_p),
        "dc_now": ([], ctypes.c_uint32),
        "dc_advance": ([h, ctypes.c_uint32], None),
        "dc_stall": ([h, ctypes.c_uint32], None),
        "dc_set_now": ([h, ctypes.c_uint32], None),
        "dc_door_command_blocked": ([h], ctypes.c_int),
        "dc_timer_pending": ([h, ctypes.c_char_p], ctypes.c_int),
        "dc_enum_name": ([ctypes.c_char_p, ctypes.c_int], ctypes.c_char_p),
        "dc_door_pending": ([ctypes.c_char_p], ctypes.c_int),
        "dc_beam_rules_out": ([ctypes.c_int] * 6, ctypes.c_int),
        "dc_state": ([h], ctypes.c_int),
        "dc_position": ([h], ctypes.c_float),
        "dc_door_state_calls": ([h], ctypes.c_int),
        "dc_set_position": ([h, ctypes.c_float], None),
        "dc_motor_on": ([h], ctypes.c_int),
        "dc_set_durations": ([h, ctypes.c_float, ctypes.c_float], None),
        "dc_set_closing_delay": ([h, ctypes.c_uint8], None),
        "dc_set_obstruction_detected": ([h, ctypes.c_int], None),
        "dc_duration": ([h, ctypes.c_int], ctypes.c_float),
        "dc_open": ([h], None),
        "dc_close": ([h], None),
        "dc_stop": ([h], None),
        "dc_toggle": ([h], None),
        "dc_stop_on_state": ([h, ctypes.c_int], None),
        "dc_move_to_position": ([h, ctypes.c_float], None),
        "dc_restore_position": ([h, ctypes.c_float], None),
        "dc_received": ([h, ctypes.c_int], None),
        "dc_to_battery_state": ([ctypes.c_int, ctypes.c_int], ctypes.c_int),
        "dc_to_ttc_state": ([ctypes.c_int, ctypes.c_int], ctypes.c_int),
        "dc_pin_obstruction": ([h, ctypes.c_int], None),
        "dc_obstruction": ([h], ctypes.c_char_p),
        "dc_obstruction_check": (
            [h] + [ctypes.c_uint32] * 3 + [ctypes.c_int] * 2,
            ctypes.c_int,
        ),
        "dc_obstruction_input_loop": ([h, ctypes.c_int, ctypes.c_int], None),
        "dc_uart_rx": ([h, ctypes.c_int], None),
        "dc_uart_unread": ([h], ctypes.c_int),
        "dc_read_command": ([h], ctypes.c_int),
        "dc_sp1_expect_echo": ([h, ctypes.c_int], None),
        "dc_sp1_to_command_type": ([ctypes.c_int, ctypes.c_int], ctypes.c_int),
        "dc_sp2_to_command_type": ([ctypes.c_int, ctypes.c_int], ctypes.c_int),
        "dc_sp1_status": ([h, ctypes.c_int], None),
        "dc_sp1_set_0x37_panel": ([h, ctypes.c_int], None),
        "dc_sp1_opener_fresh_ms": ([], ctypes.c_uint32),
        "dc_sp1_door_moving": ([h], ctypes.c_int),
        "dc_sp1_rx": ([h, ctypes.c_int, ctypes.c_int], None),
        "dc_light": ([h, ctypes.c_int], None),
        "dc_lock": ([h, ctypes.c_int], None),
        "dc_sp1_start_wall_panel_search": ([h], None),
        "dc_sp1_emulating": ([h], ctypes.c_int),
        "dc_sp1_light_state": ([h], ctypes.c_int),
        "dc_sp1_lock_state": ([h], ctypes.c_int),
        "dc_sp1_enqueue": ([h, ctypes.c_int], None),
        "dc_sp1_run": ([h, ctypes.c_uint32, ctypes.c_int], None),
        "dc_sp1_run_ticking": ([h], None),
        "dc_sp2_status": ([h, ctypes.c_int, ctypes.c_int, ctypes.c_int], None),
        "dc_sp2_buffer_status": ([h, ctypes.c_int], None),
        "dc_set_clock": ([h, ctypes.c_uint32], None),
        "dc_ttc_countdown_shown": ([ctypes.c_int, ctypes.c_int], ctypes.c_int),
        "dc_sp2_rx_flood": ([h, ctypes.c_int], None),
        "dc_const": ([ctypes.c_char_p], ctypes.c_int),
        "dc_sp2_line_busy": ([h, ctypes.c_int], None),
        "dc_sp2_transmit": ([h], None),
        "dc_sp2_query_status": ([h], None),
        "dc_sp2_sync_start": ([h], None),
        "dc_sp2_sync_pass": ([h], ctypes.c_int),
        "dc_sp2_clear_paired": ([h, ctypes.c_int], None),
        "dc_sp2_learn": ([h, ctypes.c_int], None),
        "dc_sp2_advance_code": ([h, ctypes.c_int], None),
        "dc_sp2_openings": ([h, ctypes.c_int], None),
        "dc_sp2_paired": ([h, ctypes.c_int, ctypes.c_int], None),
        "dc_sp2_counts": ([h, ctypes.c_int], ctypes.c_int),
        "dc_cq_add": ([h] + [ctypes.c_int] * 4, ctypes.c_int),
        "dc_cq_cancel_door": ([h], ctypes.c_int),
        "dc_cq_size": ([], ctypes.c_int),
        "dc_cq_pop": ([h], None),
        "dc_cq_dump": ([h], None),
        "dc_sp2_command": (
            [h, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int],
            None,
        ),
        "dc_sp2_arrive": (
            [h, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int],
            None,
        ),
        "dc_sp2_close_with_warning": ([h], None),
        "dc_sp2_ttc_hold": ([h, ctypes.c_int], None),
        "dc_sp2_ttc_set_limit_option": ([h, ctypes.c_int], None),
        "dc_ttc_limit_option_count": ([], ctypes.c_int),
        "dc_ttc_limit_option_seconds": ([ctypes.c_int], ctypes.c_int),
        "dc_sp2_sync_ttc": ([h], None),
        "dc_dry_open_limit": ([h, ctypes.c_int], None),
        "dc_dry_close_limit": ([h, ctypes.c_int], None),
        "dc_dry_sync": ([h, ctypes.c_int, ctypes.c_int], None),
        "dc_dry_wall_button": ([h, ctypes.c_int], None),
        "dc_dry_discrete_pins": ([h, ctypes.c_int, ctypes.c_int], None),
        "dc_dry_stop_reverses_while_closing": ([h, ctypes.c_int], None),
        "dc_dry_line_release_armed": ([h], ctypes.c_int),
        "dc_dry_beam_break": (
            [h] + [ctypes.c_uint32] * 3 + [ctypes.c_int],
            ctypes.c_int,
        ),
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
        "de_report_received": ([h, ctypes.c_int], ctypes.c_int),
        "de_move_began": ([h, ctypes.c_uint32], ctypes.c_uint32),
        "de_move_arrived": ([h, ctypes.c_uint32], ctypes.c_uint32),
        "de_position_measured": ([h], ctypes.c_int),
        "de_stop_wait_ms": ([h, ctypes.c_uint32], ctypes.c_uint32),
        "de_press_sent": ([h, ctypes.c_int], None),
        "de_position_stop_sent": ([h], None),
        "de_stop_called_off": ([h], None),
        "de_show_arrived": ([h], None),
        "de_move_starting": ([h], ctypes.c_int),
        "de_stop_missed": ([h], ctypes.c_int),
        "de_set_pending": ([h, ctypes.c_int], None),
        "de_take_stop_sent": ([h], ctypes.c_int),
        "de_take_position_stop": ([h], ctypes.c_int),
        "de_sensor_shown": ([h], ctypes.c_float),
        "de_sync": ([h], None),
        "de_loop": ([h], None),
        "de_wire": ([h, h], None),
        "de_set_encoder_sensor": ([h], None),
        "de_setup_encoder_sensor": ([h], None),
        "pr_new_flash": ([ctypes.c_int], None),
        "pr_reboot": ([], None),
        "pr_setup_complete": ([], None),
        "pr_loads": ([], ctypes.c_int),
        "pr_words_taken": ([], ctypes.c_int),
        "pr_word": ([ctypes.c_int], ctypes.c_uint32),
        "pr_other_value": ([], ctypes.c_uint32),
        "pr_save_other_value": ([ctypes.c_uint32], None),
        "oi_new": ([], h),
        "oi_free": ([h], None),
        "oi_wire": ([h], None),
        "oi_setup": ([h], None),
        "oi_line": ([h, ctypes.c_int], None),
        "oi_line_at": ([h, ctypes.c_int, ctypes.c_uint32], None),
        "oi_time_us": ([h, ctypes.c_uint32], None),
        "oi_loop": (
            [h, ctypes.c_uint32, ctypes.c_int, ctypes.POINTER(ctypes.c_uint32)],
            ctypes.c_int,
        ),
        "ei_new": ([], h),
        "ei_free": ([h], None),
        "ei_setup": ([h], None),
        "ei_pins": ([h, ctypes.c_int, ctypes.c_int], None),
        "ei_take_steps": ([h, ctypes.c_uint32], ctypes.c_int),
        "et_new": ([], h),
        "et_free": ([h], None),
        "et_set_reverse": ([h, ctypes.c_int], None),
        "et_step": ([h, ctypes.c_int, ctypes.c_uint32], ctypes.c_int),
        "et_end_move": ([h], ctypes.c_int),
        "et_moving": ([h], ctypes.c_int),
        "et_moving_at": ([h, ctypes.c_uint32], ctypes.c_int),
        "et_steady": ([h], ctypes.c_int),
        "et_opening": ([h], ctypes.c_int),
        "et_stopped_wait_ms": ([h], ctypes.c_uint32),
        "et_add": ([h, ctypes.c_int], None),
        "et_learn_end": ([h, ctypes.c_int], None),
        "et_end_known": ([h, ctypes.c_int], ctypes.c_int),
        "et_ends_known": ([h], ctypes.c_int),
        "et_calibrated": ([h], ctypes.c_int),
        "et_outside_ends": ([h], ctypes.c_int),
        "et_past_end": ([h, ctypes.c_int], ctypes.c_int),
        "et_end_here": ([h], ctypes.c_int),
        "et_position": ([h], ctypes.c_float),
        "et_moving_position": ([h], ctypes.c_float),
        "et_reset": ([h], None),
        "et_forget_move": ([h], None),
        "et_load": ([h, *[ctypes.c_int] * 5], None),
        "et_settings": ([h, ctypes.POINTER(ctypes.c_int)], None),
        "et_moving_steadily_at": ([h, ctypes.c_uint32], ctypes.c_int),
        "et_rest_at": ([h, ctypes.c_int], None),
        "et_steps_from_rest": ([h], ctypes.c_int),
        "et_stop_sent": ([h, ctypes.c_uint32], None),
        "et_take_stop_sent": ([h], ctypes.c_int),
        "et_position_stop_sent": ([h], None),
        "et_position_stop_called_off": ([h], None),
        "et_take_position_stop": ([h], ctypes.c_int),
        "et_take_first_update": ([h], ctypes.c_int),
        "et_intend": ([h, ctypes.c_int], None),
        "et_intended": ([h], ctypes.c_int),
        "et_intent_sent": ([h], None),
        "et_intent_called_off": ([h], None),
        "et_last_opening": ([h], ctypes.c_int),
        "et_direction_new": ([h, ctypes.c_uint32], ctypes.c_int),
        "et_direction_reported": ([h], None),
    }
    flags = VARIANTS[variant]
    absent = set()
    if "-DRATGDO_USE_ENCODER" not in flags:
        absent |= ENCODER_ONLY
    if "-DRATGDO_USE_CLOSING_DELAY" not in flags:
        absent |= CLOSING_DELAY_ONLY
    if "-DPROTOCOL_SECPLUSV1" not in flags:
        absent |= SECPLUS1_ONLY
    if "-DPROTOCOL_DRYCONTACT" not in flags:
        absent |= DRYCONTACT_ONLY
    else:
        absent |= SECPLUS_ONLY
    if "-DECHO_HANDLING" not in flags:
        absent |= ECHO_ONLY
    if "-DPROTOCOL_SECPLUSV2" not in flags:
        absent |= SECPLUS2_ONLY
    for name, (args, res) in sigs.items():
        if name in absent:
            continue
        fn = getattr(lib, name)
        fn.argtypes = args
        fn.restype = res
    return lib


def enum_name(lib: ctypes.CDLL, enum: str, value: int) -> str:
    """The log name of value in the ENUM or ENUM_SPARSE enum called enum, from the build."""
    name = lib.dc_enum_name(enum.encode(), value)
    if name is None:
        raise ValueError(f"dc_enum_name() does not list {enum}")
    return name.decode()


def state_names(lib: ctypes.CDLL) -> list[str]:
    """DoorState names by value, read from the build so the enum order is not copied here."""
    names = ["UNKNOWN"]
    while (name := enum_name(lib, "DoorState", len(names))) != "UNKNOWN":
        names.append(name)
    return names


@dataclass
class Event:
    """One line of what the code did: a state, an action sent, a log line, a timer, a save."""

    t: int
    kind: str
    text: str

    def __str__(self) -> str:
        return f"{self.t} {self.kind} {self.text}"


def _tx_text(event: Event, codes: bool) -> str:
    """A "tx" event's packet, without its rolling code unless codes is True."""
    return event.text if codes else event.text.rsplit(" code=", 1)[0]


class Door:
    """One DoorControl instance with simulated time.

    Every state published, door action sent, log line, timer fired and calibration saved is
    recorded as an Event; mark() and since() select the events after a point in the test.
    """

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.h = lib.dc_new()
        self.events: list[Event] = []
        self.state_names = state_names(lib)
        # +1 when a step toward open counts up, -1 with Encoder Reverse on (reverse_counting())
        self.open_sign = 1
        # For _gap(): the most pulses a check counted, and the gap still open
        self.most_pulses = 1
        self.open_gap_us = 0

    def close_handle(self) -> None:
        self.lib.dc_free(self.h)

    def _collect(self) -> None:
        for line in self.lib.dc_events().decode().splitlines():
            t, kind, text = (line.split(" ", 2) + [""])[:3]
            self.events.append(Event(int(t), kind, text))

    def _call(self, fn: ctypes._CFuncPtr, *args: object) -> Door:
        """Call a harness function on this door and record what it did."""
        fn(self.h, *args)
        self._collect()
        return self

    # setup
    def load(  # noqa: PLR0913
        self,
        minimum: int,
        maximum: int,
        last: int,
        min_cal: bool,
        max_cal: bool,
        *,
        reverse: bool | None = None,
    ) -> Door:
        """Boot with this saved calibration, as setup_encoder_sensor() and sync() restore it.
        reverse: the direction Security+ saved with it, None for none (a calibration saved
        before directions were)."""
        saved_min = int(min_cal)
        if reverse is not None:
            saved_min |= ENC_SAVED_DIRECTION_KNOWN | (ENC_SAVED_REVERSE * reverse)
        return self.load_saved(minimum, maximum, last, saved_min, int(max_cal))

    def load_saved(  # noqa: PLR0913
        self, minimum: int, maximum: int, last: int, min_cal: int, max_cal: int
    ) -> Door:
        """Boot with the RATGDOEncoderSettings fields as saved, such as a "save" event's."""
        self.lib.dc_load_calibration(self.h, minimum, maximum, last, min_cal, max_cal)
        return self.recalculate()

    def calibrated(
        self, closed: int = 0, opened: int = 100, at: int = 0, reverse: bool = False
    ) -> Door:
        """Boot with a full saved calibration and the count at `at`, the direction known (on
        Security+); the boot events are dropped."""
        self.load(closed, opened, at, True, True, reverse=reverse)
        self.events.clear()
        return self

    def durations(self, opening: float, closing: float) -> Door:
        self.lib.dc_set_durations(self.h, opening, closing)
        return self

    def closing_delay(self, seconds: int) -> Door:
        self.lib.dc_set_closing_delay(self.h, seconds)
        return self

    def obstruction_sensor(self) -> Door:
        self.lib.dc_set_obstruction_detected(self.h, 1)
        return self

    def reverse_counting(self) -> Door:
        """Encoder Reverse on, for an encoder fitted the other way round: it counts down toward
        open. steps() and soft_stop() still take +1 for open, -1 for close."""
        self.open_sign = -1
        return self.reverse()

    def reverse(self, on: bool = True) -> Door:
        self.lib.dc_set_reverse(self.h, int(on))
        return self

    # inputs
    def wait(self, ms: int) -> Door:
        return self._call(self.lib.dc_advance, ms)

    def stall(self, ms: int) -> Door:
        """A main loop late by ms: the timers due meanwhile all run at the late time, in order."""
        return self._call(self.lib.dc_stall, ms)

    def set_now(self, now: int) -> Door:
        """Set the clock, e.g. just before the millis() rollover at 2**32; the timers are not
        moved, so call it before anything queues one. On Security+ 1.0 the last byte read and
        sent are set to 1 s before it."""
        self.lib.dc_set_now(self.h, now)
        return self

    def steps(self, n: int, direction: int, gap: int = 300) -> Door:
        """n encoder steps (+1 open, -1 close), `gap` ms apart, starting now."""
        for i in range(n):
            if i:
                self.wait(gap)
            self._call(self.lib.dc_step, direction * self.open_sign)
        return self

    def soft_stop_steps(self, n: int, direction: int) -> Door:
        """n steps at a real door's pace: 150 ms apart, then the soft-stop slowdown into the end
        (soft_stop()), starting now."""
        return self.steps(n - len(SOFT_STOP_GAPS), direction, 150).soft_stop(direction)

    def soft_stop(self, direction: int) -> Door:
        """The last steps of a full move, SOFT_STOP_GAPS apart."""
        for gap in SOFT_STOP_GAPS:
            self.wait(gap).steps(1, direction)
        return self

    # the packet readers
    def uart(self, *data: int) -> Door:
        """Bytes the UART receives, unread until read()."""
        for byte in data:
            self.lib.dc_uart_rx(self.h, byte)
        return self

    def read(self) -> str | None:
        """One Secplus1 or Secplus2 read_command_() call: the packet it returned, as hex, or None."""
        mark = self.mark()
        returned = self.lib.dc_read_command(self.h)
        self._collect()
        packets = [e.text for e in self.since(mark, "packet")]
        assert len(packets) == returned
        return packets[0] if packets else None

    @property
    def unread(self) -> int:
        """Bytes still in the UART."""
        return self.lib.dc_uart_unread(self.h)

    def expect_echo(self, byte: int) -> Door:
        """ESP8266, Security+ 1.0: ratgdo sent this byte, whose echo follows the bytes unread."""
        return self._call(self.lib.dc_sp1_expect_echo, byte)

    def open(self) -> Door:
        return self._call(self.lib.dc_open)

    def close(self) -> Door:
        return self._call(self.lib.dc_close)

    def stop(self) -> Door:
        return self._call(self.lib.dc_stop)

    def toggle(self) -> Door:
        return self._call(self.lib.dc_toggle)

    def stop_on(self, state: str) -> Door:
        """A door state subscriber sends a Stop as this state is next published, once."""
        return self._call(self.lib.dc_stop_on_state, self.state_names.index(state))

    def position(self, value: float) -> Door:
        return self._call(self.lib.dc_move_to_position, value)

    def restored_position(self, value: float) -> Door:
        """The cover's position saved before a restart, restored at boot before any report."""
        self.lib.dc_restore_position(self.h, value)
        return self

    def received(self, state: str) -> Door:
        return self._call(self.lib.dc_received, self.state_names.index(state))

    def status(self, resp: int) -> Door:
        """One QUERY_DOOR_STATUS response from a Security+ 1.0 opener."""
        return self._call(self.lib.dc_sp1_status, resp)

    def opener(self, state: str) -> Door:
        """A Security+ 1.0 opener reporting `state` on two polls in a row, which confirms it."""
        return self.status(SECPLUS1_STATUS[state]).status(SECPLUS1_STATUS[state])

    def rx(self, req: int, resp: int = 0) -> Door:
        """A Security+ 1.0 command read from the bus: a request byte and its response, if any."""
        return self._call(self.lib.dc_sp1_rx, req, resp)

    def pin(self, obstructed: bool) -> Door:
        """A beam pin reading, as ObstructionInput::loop() passes it on: a clear one detects the sensor."""
        return self._call(self.lib.dc_pin_obstruction, int(obstructed))

    def obstruction_pin_checks(
        self, ms: int, *, wired: bool = True, line_high: bool = False
    ) -> Door:
        """Runs the hub's beam pin checks for ms, one every 51 ms. The line stays low (sensor
        asleep) unless line_high; wired=False means input_obst_pin: none."""
        for _ in range(ms // 51):
            self.wait(51)
            self._call(self.lib.dc_obstruction_input_loop, int(wired), int(line_high))
        return self

    def obstruction_checks(
        self,
        ms: int,
        pulses: int,
        line_high: bool = False,
        awake: bool = True,
        gap_us: int | None = None,
    ) -> Door:
        """ObstructionInput::loop()'s checks for ms, one every 50 ms, each counting `pulses`; with no
        pulses the line reads `line_high` (low: the sensor is asleep). gap_us: the longest gap;
        without it, the pulses a check lacks were lost in a row (_gap())."""
        for _ in range(ms // 50):
            gap = self._gap(pulses) if gap_us is None else gap_us
            self.wait(50)
            self._call(
                self.lib.dc_obstruction_check,
                pulses,
                50,
                gap,
                int(awake),
                int(line_high),
            )
        return self

    def _gap(self, pulses: int) -> int:
        """A check's longest gap in us, with what the checks before it left open."""
        self.most_pulses = max(self.most_pulses, pulses)
        if pulses == 0:
            self.open_gap_us += 50000
            return self.open_gap_us
        lost = self.most_pulses - pulses
        gap = self.open_gap_us + (lost + 1) * 50000 // self.most_pulses
        self.open_gap_us = 0
        return gap

    def start_wall_panel_search(self) -> Door:
        """What Secplus1::sync() does after boot: look for a wall panel, else emulate one."""
        return self._call(self.lib.dc_sp1_start_wall_panel_search)

    def panel_0x37(self) -> Door:
        """A wall panel that polls with 0x37, whose single status reports are not confirmed."""
        self.lib.dc_sp1_set_0x37_panel(self.h, 1)
        return self

    def toggle_lock(self) -> Door:
        """Security+ 1.0: the lock command that changes the state asked for last, or reported: one
        press. The state must be known, as a command sends nothing before that."""
        return self.lock(self._opposite(self.lib.dc_sp1_lock_state))

    def toggle_light(self) -> Door:
        """Security+ 1.0: the light command that changes its state, as toggle_lock()."""
        return self.light(self._opposite(self.lib.dc_sp1_light_state))

    def _opposite(self, state_of: Callable[[ctypes.c_void_p], int]) -> bool:
        state = state_of(self.h)
        assert state in (OFF, ON), "report the state first"
        return state == OFF

    def other_status(self, answer: int = 0x00) -> Door:
        """Security+ 1.0: two polls with the same light and lock status, which confirm it; 0x00 is
        the light off and the lock locked."""
        return self.rx(QUERY_OTHER_STATUS, answer).rx(QUERY_OTHER_STATUS, answer)

    def enqueue(self, byte: int) -> Door:
        """Security+ 1.0: a byte put straight into the transmit queue."""
        return self._call(self.lib.dc_sp1_enqueue, byte)

    def run(self, ms: int, *, busy: bool = False) -> Door:
        """Security+ 1.0: ms of Secplus1::loop() with nothing read, which sends the queued bytes
        as they come due (see sent()); busy: other traffic keeps the bus busy, so nothing goes
        out."""
        return self._call(self.lib.dc_sp1_run, ms, int(busy))

    def run_ticking(self) -> Door:
        """Security+ 1.0: one pass of Secplus1::loop() whose clock ticks at every read."""
        return self._call(self.lib.dc_sp1_run_ticking)

    def sp2_status(  # noqa: PLR0913
        self,
        state: str,
        *,
        light: bool = False,
        lock: bool = False,
        obstructed: bool = False,
        learn: bool = False,
        on_battery: bool = False,
    ) -> Door:
        """A Security+ 2.0 STATUS packet: door state in the nibble, the rest in byte1 and byte2.

        Byte1 bit 6 is 1 when the beam is clear (0 is OBSTRUCTED).
        """
        byte1 = int(not obstructed) << 6 | int(on_battery) << 4
        byte2 = int(learn) << 5 | int(light) << 1 | int(lock)
        return self._call(
            self.lib.dc_sp2_status, self.state_names.index(state), byte1, byte2
        )

    def sp2_status_buffered(self, state: str) -> Door:
        """A Security+ 2.0 STATUS that waits unread in the UART for the next loop pass."""
        self.lib.dc_sp2_buffer_status(self.h, self.state_names.index(state))
        return self

    def sp2_rx_flood(self, state: str | None) -> Door:
        """Security+ 2.0 reception that never pauses: a STATUS with this state is buffered again
        as each one is read; None ends it."""
        self.lib.dc_sp2_buffer_status(
            self.h, self.state_names.index(state or "UNKNOWN")
        )
        self.lib.dc_sp2_rx_flood(self.h, state is not None)
        return self

    def set_clock(self, epoch: int) -> Door:
        """Security+ 2.0: the time component's clock set to these UTC epoch seconds."""
        return self._call(self.lib.dc_set_clock, epoch)

    def sp2_motor_on(self) -> Door:
        """A Security+ 2.0 MOTOR_ON packet: the opener's motor started."""
        return self.sp2_arrive(MOTOR_ON)

    def line_busy(self, busy: bool = True) -> Door:
        """Security+ 2.0: packets wait while the line is busy (a collision, or no opener)."""
        self.lib.dc_sp2_line_busy(self.h, int(busy))
        return self

    def transmit(self) -> Door:
        """Security+ 2.0: retry a pending packet, as the main loop does."""
        return self._call(self.lib.dc_sp2_transmit)

    def light(self, on: bool = True) -> Door:
        """A light command, as set_light() sends it."""
        return self._call(self.lib.dc_light, int(on))

    def lock(self, locked: bool = True) -> Door:
        """A lock command, as set_lock() sends it: lock (True) or unlock (False)."""
        return self._call(self.lib.dc_lock, int(locked))

    def free_line(self, wait_ms: int) -> Door:
        """Security+ 2.0: the line clears; the main loop sends what waited, for wait_ms."""
        return self.line_busy(False).transmit().wait(wait_ms)

    def query_status(self) -> Door:
        """Security+ 2.0: a GET_STATUS packet, as Secplus2::query_status() sends it."""
        return self._call(self.lib.dc_sp2_query_status)

    def clear_paired(self, kind: int) -> Door:
        """Security+ 2.0: clear paired devices, by PairedDevice (0 ALL to 4 ACCESSORY)."""
        return self._call(self.lib.dc_sp2_clear_paired, kind)

    def learn(self, on: bool) -> Door:
        """Security+ 2.0: turn learn mode on or off."""
        return self._call(self.lib.dc_sp2_learn, int(on))

    def sync_start(self) -> Door:
        """Security+ 2.0: what Secplus2Door::sync() does before its first pass."""
        self.lib.dc_sp2_sync_start(self.h)
        return self

    def sync_pass(self) -> bool:
        """Security+ 2.0: one pass of Secplus2Door::sync_pass_(), which queues a query for each
        value still unknown; True while one is."""
        unsynced = bool(self.lib.dc_sp2_sync_pass(self.h))
        self._collect()
        return unsynced

    def advance_code(self, delta: int) -> Door:
        """Security+ 2.0: move the rolling code on, as the rolling code setter can."""
        self.lib.dc_sp2_advance_code(self.h, delta)
        return self

    def openings(self, count: int) -> Door:
        """Security+ 2.0: the OPENINGS reply a sync waits for."""
        self.lib.dc_sp2_openings(self.h, count)
        return self

    def paired(self, kind: int, count: int) -> Door:
        """Security+ 2.0: a PAIRED_DEVICES reply, by PairedDevice (0 ALL to 4 ACCESSORY)."""
        self.lib.dc_sp2_paired(self.h, kind, count)
        return self

    def count(self, which: int) -> int:
        """Security+ 2.0: a paired device count as stored, by PairedDevice; 5 the openings."""
        return int(self.lib.dc_sp2_counts(self.h, which))

    def sp2_command(
        self, command_type: int, nibble: int = 0, byte1: int = 0, byte2: int = 0
    ) -> Door:
        """Security+ 2.0: any other command, by its CommandType value (secplus2_door.h)."""
        return self._call(self.lib.dc_sp2_command, command_type, nibble, byte1, byte2)

    def sp2_arrive(
        self, command_type: int, nibble: int = 0, byte1: int = 0, byte2: int = 0
    ) -> Door:
        """Security+ 2.0: a packet from the opener, by its CommandType value."""
        return self._call(self.lib.dc_sp2_arrive, command_type, nibble, byte1, byte2)

    def battery(self, byte1: int) -> Door:
        """Security+ 2.0: a BATTERY_STATUS packet, the state in byte1 (0x06 charging, 0x08 full)."""
        return self.sp2_arrive(BATTERY_STATUS, 0, byte1)

    def beam(self, byte2: int, byte1: int = 0) -> Door:
        """Security+ 2.0: an OBST_1 packet, the beam in byte2 (0x08 broken, 0x00 clear)."""
        return self.sp2_arrive(OBST_1, 0, byte1, byte2)

    def ttc_state(self, byte1: int) -> Door:
        """Security+ 2.0: a TTC_STATE packet, the state in byte1 (0x02 counting, 0x0a holding)."""
        return self.sp2_arrive(TTC_STATE, 0, byte1)

    def ttc_hold(self, hold: bool) -> Door:
        """Security+ 2.0: the hold auto close switch turned on or off."""
        return self._call(self.lib.dc_sp2_ttc_hold, int(hold))

    def close_with_warning(self) -> Door:
        """Security+ 2.0: the "Close with warning" button."""
        return self._call(self.lib.dc_sp2_close_with_warning)

    def ttc_check(self) -> Door:
        """Security+ 2.0: the opener's own TTC_GET_STATE (nibble 1), as it sends before closing."""
        return self.sp2_arrive(TTC_GET_STATE, 1)

    def ttc_set_limit(self, seconds: int) -> Door:
        """Security+ 2.0: the auto close time select set to the option of these seconds (0 for Off)."""
        minutes, rest = divmod(seconds, 60)
        assert rest == 0, seconds
        return self.ttc_set_limit_option(TTC_LIMIT_MINUTES.index(minutes))

    def ttc_set_limit_option(self, index: int) -> Door:
        """Security+ 2.0: the auto close time select set to this option (the last is Other)."""
        return self._call(self.lib.dc_sp2_ttc_set_limit_option, index)

    def ttc_limit(self, seconds: int) -> Door:
        """Security+ 2.0: a TTC_LIMIT packet, the opener's auto close limit."""
        return self.sp2_arrive(TTC_LIMIT, 0, *seconds_bytes(seconds))

    def ttc_countdown(self, seconds: int) -> Door:
        """Security+ 2.0: a TTC_COUNTDOWN packet, the seconds left."""
        return self.sp2_arrive(TTC_COUNTDOWN, 0, *seconds_bytes(seconds))

    def ttc_set_limit_seen(self, seconds: int) -> Door:
        """Security+ 2.0: a TTC_SET_LIMIT another device (a wall control) sent."""
        return self.sp2_arrive(TTC_SET_LIMIT, 0, *seconds_bytes(seconds))

    def sync_ttc(self) -> Door:
        """Security+ 2.0: what Secplus2Door::sync() does for the TTC state after its first pass."""
        return self._call(self.lib.dc_sp2_sync_ttc)

    def open_limit(self, reached: bool) -> Door:
        """The dry contact open limit switch input."""
        return self._call(self.lib.dc_dry_open_limit, int(reached))

    def close_limit(self, reached: bool) -> Door:
        """The dry contact close limit switch input."""
        return self._call(self.lib.dc_dry_close_limit, int(reached))

    def sync(self, *, opened: bool = False, closed: bool = False) -> Door:
        """Dry contact: a sync, as after boot, that finds these limit switches on. They have not
        reported it."""
        return self._call(self.lib.dc_dry_sync, int(opened), int(closed))

    def wall_button(self, pressed: bool) -> Door:
        """One read of the dry contact control line: shorted by a button or not."""
        return self._call(self.lib.dc_dry_wall_button, int(pressed))

    @property
    def line_release_armed(self) -> bool:
        """Dry contact on an ESP8266: whether a hang now would release the outputs."""
        return bool(self.lib.dc_dry_line_release_armed(self.h))

    def beam_break(self, pulses: int, elapsed_ms: int = 50, awake: bool = True) -> bool:
        """Dry contact: an obstruction check, as ObstructionInput::loop() passes it on (``awake``: the
        sensor has not read asleep for 700 ms). True when it is a beam break.
        """
        gap = self._gap(pulses)
        return bool(
            self.lib.dc_dry_beam_break(self.h, pulses, elapsed_ms, gap, int(awake))
        )

    def discrete_pins(self, controls: bool = True, open_fitted: bool = True) -> Door:
        """Fit the optional discrete open and close outputs; with ``controls`` (discrete_controls)
        they are wired to the opener's own Open and Close inputs, otherwise only configured, as in
        every shipped config. ``open_fitted`` False: only the close output is configured.
        """
        self.lib.dc_dry_discrete_pins(self.h, int(controls), int(open_fitted))
        return self

    def stop_reverses_while_closing(self, on: bool = True) -> Door:
        """Stop reverses while closing (a planned configuration switch): a press while closing
        reverses the door.
        """
        self.lib.dc_dry_stop_reverses_while_closing(self.h, int(on))
        return self

    def recalculate(self) -> Door:
        return self._call(self.lib.dc_recalculate)

    def reset_calibration(self) -> Door:
        return self._call(self.lib.dc_reset_calibration)

    # outputs
    @property
    def state(self) -> str:
        return self.state_names[self.lib.dc_state(self.h)]

    @property
    def opener_fresh_ms(self) -> int:
        """Security+ 1.0: how long the opener's OBSTRUCTED answer to 0x39 counts."""
        return self.lib.dc_sp1_opener_fresh_ms()

    @property
    def obstruction(self) -> str:
        """The obstruction state shown."""
        return self.lib.dc_obstruction(self.h).decode()

    @property
    def door_moving(self) -> bool:
        """Security+ 1.0: whether ratgdo still polls the door status as if it were moving."""
        return bool(self.lib.dc_sp1_door_moving(self.h))

    @property
    def emulating(self) -> bool:
        """Security+ 1.0 wall panel emulation is running."""
        return bool(self.lib.dc_sp1_emulating(self.h))

    @property
    def reversed(self) -> bool:
        return bool(self.lib.dc_reverse(self.h))

    @property
    def manually_operated(self) -> bool:
        return bool(self.lib.dc_manually_operated(self.h))

    def set_position(self, position: float) -> Door:
        return self._call(self.lib.dc_set_position, position)

    @property
    def door_state_calls(self) -> int:
        """How often the subscriber of the door state has run; it hears of a new position too."""
        return self.lib.dc_door_state_calls(self.h)

    def duration(self, closing: bool = False) -> float:
        return self.lib.dc_duration(self.h, int(closing))

    def timer_pending(self, name: str) -> bool:
        pending = self.lib.dc_timer_pending(self.h, name.encode())
        if pending < 0:
            raise ValueError(f"no timer is named {name!r}")
        return bool(pending)

    @property
    def queue_size(self) -> int:
        """Security+ 2.0: CommandQueue::SIZE."""
        return int(self.lib.dc_cq_size())

    @property
    def motor_on(self) -> bool:
        """Whether the motor sensor shows the motor on."""
        return bool(self.lib.dc_motor_on(self.h))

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

    def pins(self, mark: int = 0) -> list[Event]:
        """Dry contact output writes, e.g. Event(t, "pin", "tx 1")."""
        return self.since(mark, "pin")

    def transmits(self, mark: int = 0, codes: bool = True) -> list[str]:
        """What went to the opener: Security+ 1.0 bytes by name (e.g. TOGGLE_DOOR_PRESS), or
        Security+ 2.0 packets (e.g. LIGHT nibble=1 byte1=0 byte2=0 code=0), without the rolling
        code if codes is False."""
        return [_tx_text(e, codes) for e in self.since(mark, "tx")]

    def timed_transmits(
        self, mark: int = 0, codes: bool = True, start: int = 0
    ) -> list[str]:
        """transmits(), each with the time it went out (ms after start)."""
        return [f"{e.t - start} {_tx_text(e, codes)}" for e in self.since(mark, "tx")]

    def published(self, mark: int = 0, prefix: str = "") -> list[str]:
        """What the entities published since mark, e.g. "ttc Counting"; only those starting
        with prefix when one is given."""
        return [
            e.text for e in self.since(mark, "publish") if e.text.startswith(prefix)
        ]

    def sent(self, mark: int = 0) -> list[str]:
        """Bytes Security+ 1.0 wrote to the bus, as hex, e.g. 38."""
        return [e.text for e in self.since(mark, "sent")]

    def presses(self, mark: int = 0) -> int:
        """Security+ 1.0 door presses that went out; toggles() counts those queued."""
        return self.sent(mark).count("30")

    def toggles(self, mark: int = 0) -> int:
        return self.transmits(mark).count("TOGGLE_DOOR_PRESS")

    def reports(self, mark: int = 0, prefix: str = "") -> list[str]:
        """What was reported to RATGDOComponent, e.g. "light ON", optionally only one kind."""
        return [
            e.text for e in self.since(mark, "received") if e.text.startswith(prefix)
        ]

    def states(self, mark: int = 0) -> list[str]:
        return [e.text for e in self.since(mark, "state")]

    def logs(self, needle: str, mark: int = 0) -> list[Event]:
        return [e for e in self.since(mark, "log") if needle in e.text]

    def timer_runs(self, name: str, mark: int = 0, start: int = 0) -> list[int]:
        """When the named timer ran (ms after start)."""
        return [e.t - start for e in self.since(mark, "timer") if e.text == name]

    def obstructions(self, mark: int = 0) -> list[str]:
        """Each obstruction state shown, in order."""
        return [e.text for e in self.since(mark, "obstruction")]

    def log_texts(self, needle: str, mark: int = 0) -> list[str]:
        """The text of each log line with needle in it, level letter first."""
        return [e.text for e in self.logs(needle, mark)]

    def ttc_log_texts(self, what: str = "", mark: int = 0) -> list[str]:
        """log_texts() of auto close, without the hub's line for each report ("TTC limit=300s")."""
        report = re.compile(r"D TTC \w+=")
        return [t for t in self.log_texts(f" TTC {what}", mark) if not report.match(t)]

    def trace(self, mark: int = 0) -> str:
        """The events as text, for assertion messages."""
        return "\n".join(str(e) for e in self.since(mark))


# The values the tests use from the C++ side, defined once here; test_constants.py checks each
# against the build (dc_const())
# Security+ 2.0 CommandType values (secplus2_command.h) the tests send directly
GET_STATUS = 0x080
LEARN = 0x181
LOCK = 0x18C
DOOR_ACTION = 0x280
LIGHT = 0x281
GET_PAIRED_DEVICES = 0x307
CLEAR_PAIRED_DEVICES = 0x30D
TTC_SET_LIMIT = 0x402
GET_OPENINGS = 0x48B
GET_BATTERY = 0x09C
OBST_1 = 0x084
BATTERY_STATUS = 0x09D
MOTOR_ON = 0x284
MOTION = 0x285
TTC_GET_STATE = 0x0A0
TTC_GET_LIMIT = 0x400
TTC_ACTION = 0x408
TTC_STATE = 0x0A1
TTC_LIMIT = 0x401
TTC_COUNTDOWN = 0x40A
# TtcState (ratgdo_state.h), the byte1 of a TTC_STATE packet
TTC_ENABLED_COUNTING = 0x02
TTC_DISABLED = 0x09
TTC_ENABLED_HOLDING = 0x0A
TTC_ENABLED_READY = 0x0C
TTC_INITIALIZING_ENABLED = 0x0D
TTC_INITIALIZING_DISABLED = 0x0E
TTC_CLOSING_ALERT = 0x0B
# Not a TtcState: logged and ignored, so the state stays unknown
TTC_UNDECODED = 0x05
# TTC_STATE byte1 a wall control answers the opener's TTC check with
TTC_WALL_CONTROL_ACK = 0x01
# A TTC_GET_STATE this soon after ratgdo's own is the opener passing it on
TTC_RELAYED_QUERY_MS = 500
# ratgdo answers the opener's auto close check this long after it
TTC_ANSWER_DELAY_MS = 300
# How long the opener reports Charging or no battery before it shows (Secplus2Door)
BATTERY_SETTLED_MS = 120000
# How long after a STATUS the opener's own battery report may take (Secplus2Door)
BATTERY_REPORT_LAG_MS = 1000
# How long after a beam break a STATUS packet may still say clear (Secplus2Door)
BEAM_STATUS_LAG_MS = 10000
# Counting taken from a countdown is read back this long after it or the check
TTC_COUNTING_CHECK_MS = TTC_ANSWER_DELAY_MS + TTC_RELAYED_QUERY_MS
# A check left unanswered this soon after a countdown warns
TTC_COUNTDOWN_RECENT_MS = 70000
# A limit request reads the limit back this long after its packet went out
TTC_READ_BACK_MS = 1500
# ttc_close_at_update(): the republish threshold, and seconds = counts * NUM / DEN
TTC_CLOSE_AT_RESYNC_S = 2
TTC_COUNT_S_NUM = 127
TTC_COUNT_S_DEN = 120
# Security+ 2.0 packets go out at least this far apart
TX_MIN_GAP_MS = 150
# DoorAction, the nibble of a DOOR_ACTION press
CLOSE, OPEN, TOGGLE, STOP, NO_DOOR_ACTION = 0, 1, 2, 3, 4
# The nibble of a light or lock command, and the light and lock states: ON is locked too
OFF, ON = 0, 1
SP2_CONSTANTS = {
    "GET_STATUS": GET_STATUS,
    "LEARN": LEARN,
    "LOCK": LOCK,
    "DOOR_ACTION": DOOR_ACTION,
    "LIGHT": LIGHT,
    "MOTOR_ON": MOTOR_ON,
    "MOTION": MOTION,
    "GET_PAIRED_DEVICES": GET_PAIRED_DEVICES,
    "CLEAR_PAIRED_DEVICES": CLEAR_PAIRED_DEVICES,
    "TTC_SET_LIMIT": TTC_SET_LIMIT,
    "GET_OPENINGS": GET_OPENINGS,
    "GET_BATTERY": GET_BATTERY,
    "BATTERY_STATUS": BATTERY_STATUS,
    "OBST_1": OBST_1,
    "TTC_GET_STATE": TTC_GET_STATE,
    "TTC_ACTION": TTC_ACTION,
    "TTC_STATE": TTC_STATE,
    "TTC_LIMIT": TTC_LIMIT,
    "TTC_COUNTDOWN": TTC_COUNTDOWN,
    "TTC_ENABLED_COUNTING": TTC_ENABLED_COUNTING,
    "TTC_DISABLED": TTC_DISABLED,
    "TTC_ENABLED_HOLDING": TTC_ENABLED_HOLDING,
    "TTC_ENABLED_READY": TTC_ENABLED_READY,
    "TTC_INITIALIZING_ENABLED": TTC_INITIALIZING_ENABLED,
    "TTC_INITIALIZING_DISABLED": TTC_INITIALIZING_DISABLED,
    "TTC_CLOSING_ALERT": TTC_CLOSING_ALERT,
    "TTC_WALL_CONTROL_ACK": TTC_WALL_CONTROL_ACK,
    "TTC_RELAYED_QUERY_MS": TTC_RELAYED_QUERY_MS,
    "BATTERY_REPORT_LAG_MS": BATTERY_REPORT_LAG_MS,
    "BATTERY_SETTLED_MS": BATTERY_SETTLED_MS,
    "BEAM_STATUS_LAG_MS": BEAM_STATUS_LAG_MS,
    "TTC_ANSWER_DELAY_MS": TTC_ANSWER_DELAY_MS,
    "TTC_COUNTING_CHECK_MS": TTC_COUNTING_CHECK_MS,
    "TTC_COUNTDOWN_RECENT_MS": TTC_COUNTDOWN_RECENT_MS,
    "TTC_READ_BACK_MS": TTC_READ_BACK_MS,
    "TTC_CLOSE_AT_RESYNC_S": TTC_CLOSE_AT_RESYNC_S,
    "TTC_COUNT_S_NUM": TTC_COUNT_S_NUM,
    "TTC_COUNT_S_DEN": TTC_COUNT_S_DEN,
    "TX_MIN_GAP_MS": TX_MIN_GAP_MS,
    "CLOSE": CLOSE,
    "OPEN": OPEN,
    "TOGGLE": TOGGLE,
    "STOP": STOP,
    "OFF": OFF,
    "ON": ON,
}

# Dry contact obstruction checks (BeamBreaks), checked against the build (dc_const())
PULSE_AVERAGE_CHECKS = 40  # BeamBreaks::AVERAGE_CHECKS
OBSTRUCTION_PULSES_LOWER_LIMIT = 3  # a check with no more pulses does not read clear
ASLEEP_SETTLE_MS = 700  # a sensor awake for longer than this has settled
# Dry contact presses (dry_contact_door.h): how long one holds the button output, and how long the
# output then stays low before the next
PRESS_MS = 500
PRESS_RELEASE_MS = 100
# How long a press due while the door closes waits, with an obstruction sensor fitted, for
# ObstructionInput::loop() to read a beam break from just before it
OBSTRUCTION_READ_MS = 150
# How long the wall button must read the same before it is reported
WALL_BUTTON_DEBOUNCE_MS = 50
DRY_CONSTANTS = {
    "PULSE_AVERAGE_CHECKS": PULSE_AVERAGE_CHECKS,
    "OBSTRUCTION_PULSES_LOWER_LIMIT": OBSTRUCTION_PULSES_LOWER_LIMIT,
    "ASLEEP_SETTLE_MS": ASLEEP_SETTLE_MS,
    "PRESS_MS": PRESS_MS,
    "PRESS_RELEASE_MS": PRESS_RELEASE_MS,
    "OBSTRUCTION_READ_MS": OBSTRUCTION_READ_MS,
    "WALL_BUTTON_DEBOUNCE_MS": WALL_BUTTON_DEBOUNCE_MS,
}
# EncoderTracker's waits: the shortest and the longest for the next step before the door has stopped, and
# how long a door at an end has not moved once it has arrived
STOPPED_WAIT_MIN_MS = 2000
STOPPED_WAIT_MAX_MS = 10000
ARRIVED_MS = 500
ENCODER_CONSTANTS = {
    "STOPPED_WAIT_MIN_MS": STOPPED_WAIT_MIN_MS,
    "STOPPED_WAIT_MAX_MS": STOPPED_WAIT_MAX_MS,
    "ARRIVED_MS": ARRIVED_MS,
}
# A sensor's pulses per 50 ms check, as measured on a Genie sensor (a test value, not a constant)
OBSTRUCTION_RATE = 16
# The normal gap between them
PERIOD_US = 50000 // OBSTRUCTION_RATE

# How long the line must be low before the opener counts the next rise as a new press: a Genie
# CM7600IC missed a press 50 ms after the previous one released, and counted one after 100 ms
OPENER_RELEASE_MS = 100
# Close at a single-button door stopped mid-close (#806), which presses up, stop and then down
# once the stopped door has settled: how long a test waits for those presses to go out, and how
# soon the stop press must follow the press that sends the door up (no long move the wrong way)
CLOSE_PLAN_SETTLE_MS = 10000
WRONG_WAY_MAX_MS = 2000


def learn_obstruction_rate(
    d: Door,
    rate: int = OBSTRUCTION_RATE,
    checks: int = PULSE_AVERAGE_CHECKS,
    elapsed_ms: int = 50,
) -> Door:
    """Teach the beam its clear pulse rate without advancing the simulated clock."""
    d.most_pulses = rate
    for _ in range(checks):
        assert not d.beam_break(rate, elapsed_ms=elapsed_ms)
    return d


def flickers(d: Door, pulses: Iterable[int]) -> Door:
    """One check for each pulse count, never two lost in a row: no gap long enough for a beam break."""
    for count in pulses:
        d.obstruction_checks(50, count, gap_us=2 * PERIOD_US)
    return d


def opener_presses(d: Door, mark: int) -> list[int]:
    """When the opener saw a press: tx rising after being low for OPENER_RELEASE_MS."""
    presses: list[int] = []
    high = False
    released_at = -OPENER_RELEASE_MS
    for e in d.pins(mark):
        pin, level = e.text.split(" ")
        if pin != "tx":
            continue
        if level == "1" and not high and e.t - released_at >= OPENER_RELEASE_MS:
            presses.append(e.t)
        if level == "0" and high:
            released_at = e.t
        high = level == "1"
    return presses


# RATGDOEncoderSettings::min_calibrated's direction bits
ENC_SAVED_DIRECTION_KNOWN = 1 << 1
ENC_SAVED_REVERSE = 1 << 2


# The gaps between the last encoder steps as the opener slows into the end (soft stop)
SOFT_STOP_GAPS = (300, 500, 800, 1300, 2000, 2600)


class EndStep(NamedTuple):
    """For encoder tests from an end: a door at rest at `end`, the count at `at`, and a step
    `away` from it."""

    reverse: bool
    at: int
    away: int
    end: str
    leaving: str  # the state a move from the end shows
    returning: str  # the state a move back to it shows
    other: str  # the end a move from it comes to


END_STEPS = [
    pytest.param(
        EndStep(False, 100, -1, "OPEN", "CLOSING", "OPENING", "CLOSED"), id="open"
    ),
    pytest.param(
        EndStep(True, 0, +1, "OPEN", "CLOSING", "OPENING", "CLOSED"), id="open-reversed"
    ),
    pytest.param(
        EndStep(False, 0, +1, "CLOSED", "OPENING", "CLOSING", "OPEN"), id="closed"
    ),
    pytest.param(
        EndStep(True, 100, -1, "CLOSED", "OPENING", "CLOSING", "OPEN"),
        id="closed-reversed",
    ),
]


def saved_calibration(event: Event) -> tuple[int, int, int, int, int]:
    """The fields of a "save" event: min, max, last, min_cal and max_cal as saved."""
    fields = dict(part.split("=") for part in event.text.split())
    return tuple(int(fields[k]) for k in ("min", "max", "last", "min_cal", "max_cal"))


def press_nibble(packet: str) -> int:
    """The nibble of a DOOR_ACTION packet as transmits() shows it: its DoorAction."""
    return int(packet.split("nibble=")[1].split(maxsplit=1)[0])


# A status query as transmits(codes=False) shows it
STATUS_QUERY_PACKET = "GET_STATUS nibble=0 byte1=0 byte2=0"
# A TTC state query and the hold toggle (byte1 4, as an 880LM wall control sends HOLD and REL)
TTC_QUERY_PACKET = "TTC_GET_STATE nibble=1 byte1=0 byte2=0"
HOLD_TOGGLE_PACKET = "TTC_ACTION nibble=1 byte1=4 byte2=0"
# The limit and countdown queries, and auto close turned off (byte1 5)
TTC_LIMIT_QUERY_PACKET = "TTC_GET_LIMIT nibble=1 byte1=0 byte2=0"
TTC_COUNTDOWN_QUERY_PACKET = "TTC_GET_COUNTDOWN nibble=1 byte1=0 byte2=0"
TTC_DISABLE_PACKET = "TTC_ACTION nibble=1 byte1=5 byte2=0"
# A TTC reply this long after its query went out
TTC_REPLY_MS = 100


def seconds_bytes(seconds: int) -> tuple[int, int]:
    """A TTC limit or countdown's byte1 and byte2: the seconds, high byte first."""
    return seconds >> 8, seconds & 0xFF


def ttc_set_limit_packet(seconds: int) -> str:
    """A TTC_SET_LIMIT as transmits(codes=False) shows it."""
    byte1, byte2 = seconds_bytes(seconds)
    return f"TTC_SET_LIMIT nibble=1 byte1={byte1} byte2={byte2}"


def is_ttc_packet(packet: str) -> bool:
    return packet.startswith("TTC_")


def ttc_packets(door: Door, mark: int, start: int) -> list[str]:
    """The TTC packets sent since mark, as "<ms after start> <packet>" without the code."""
    return [
        p
        for p in door.timed_transmits(mark, codes=False, start=start)
        if is_ttc_packet(p.split(" ", 1)[1])
    ]


def ttc_names(door: Door, mark: int) -> list[str]:
    """The TTC packets sent since mark, without their times."""
    return [p for p in door.transmits(mark, codes=False) if is_ttc_packet(p)]


# ratgdo's answer to the opener's auto close check, as a wall control's
TTC_ANSWER_PACKET = "TTC_STATE nibble=1 byte1=1 byte2=0"


def answer_times(door: Door, mark: int, start: int) -> list[int]:
    """When ratgdo's answers went out since mark, in ms after start."""
    return [
        e.t - start
        for e in door.since(mark, "tx")
        if e.text.startswith(TTC_ANSWER_PACKET)
    ]


# The limit ttc_report() answers ratgdo's limit query with (10 min)
TTC_REPORT_LIMIT = 600


def ttc_report(door: Door, state: int) -> Door:
    """The opener reports this TTC state and answers the queries it brings: the limit while
    unknown, and the countdown while Counting; then a quiet second."""
    door.ttc_state(state).wait(TTC_REPLY_MS).ttc_limit(TTC_REPORT_LIMIT)
    if state == TTC_ENABLED_COUNTING:
        door.wait(TTC_REPLY_MS).ttc_countdown(240)
    return door.wait(1000)


def pressed(door: Door, mark: int = 0) -> list[str]:
    """The door presses sent since mark, as transmits(codes=False) shows them; no releases."""
    return [t for t in door.transmits(mark, codes=False) if " byte1=1 " in t]


def status_queries(door: Door, mark: int = 0) -> int:
    """How many status queries were sent since mark."""
    return door.transmits(mark, codes=False).count(STATUS_QUERY_PACKET)


def press_packet(action: int, byte2: int = 1) -> str:
    """A DOOR_ACTION press as transmits(codes=False) shows it. Byte2 is 0 for a CLOSE the opener warns of first."""
    return f"DOOR_ACTION nibble={action} byte1=1 byte2={byte2}"


def release_packet(action: int) -> str:
    """A DOOR_ACTION release as transmits(codes=False) shows it."""
    return f"DOOR_ACTION nibble={action} byte1=0 byte2=1"


def ttc_filler(value: int) -> tuple[int, int, int, int]:
    """A TTC_SET_LIMIT command (type, nibble, byte1, byte2): never merged, to fill the queue with."""
    return (TTC_SET_LIMIT, 0, 0, value)


def queue_ttc(sp2: Door, seconds: range) -> None:
    """One TTC_SET_LIMIT per value, queued through Secplus2Door."""
    for value in seconds:
        sp2.sp2_command(*ttc_filler(value))


class PinInput:
    """A class that reads pins, on its own: the harness functions that start with prefix."""

    prefix: str

    def __init__(self, lib: ctypes.CDLL) -> None:
        self.lib = lib
        self.p = getattr(lib, f"{self.prefix}_new")()

    def close(self) -> None:
        getattr(self.lib, f"{self.prefix}_free")(self.p)

    def setup(self) -> Self:
        getattr(self.lib, f"{self.prefix}_setup")(self.p)
        return self


def known_bug(reason: str) -> pytest.MarkDecorator:
    """A behaviour main gets wrong: a strict expected failure, so the fix must remove the marker.

    raises: a harness error (a missing symbol, a renamed state) must not count as the bug.
    """
    return pytest.mark.xfail(strict=True, raises=AssertionError, reason=reason)


def set_up(d: Door, reached: bool) -> None:
    """What a test starts from. Not an assert: a known_bug test must not pass for a failed setup."""
    if not reached:
        raise RuntimeError(f"the setup failed, door {d.state}\n{d.trace()}")


# Without a beam sensor a Close goes out as a TOGGLE
BEAM_SENSOR_OR_NONE = pytest.mark.parametrize(
    "fit", [lambda d: d, Door.obstruction_sensor], ids=["no beam sensor", "beam sensor"]
)
