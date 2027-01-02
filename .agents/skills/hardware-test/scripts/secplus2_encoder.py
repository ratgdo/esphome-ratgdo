"""A Security+ 2.0 encoder build against templates/secplus2_fake_opener.yaml, case by case.

  secplus2_encoder.py run DUT FAKE OUT CASE... [--key KEY] [--fake-key KEY] [--old-firmware]
                      [--serial-port PORT --capture SERIAL_CAPTURE_PY]
  secplus2_encoder.py view OUT CASE [--last]

DUT is a ratgdo build with templates/fake_encoder_esp32.yaml (templates/bench_secplus2_enc.yaml), FAKE
the fake opener wired to it. `run` appends both devices' logs and the DUT's states to OUT with host
timestamps (A = ratgdo, B = the fake, H = this script's marks), decodes ratgdo's own TX and RX packets
inline, and prints a `VERDICT <case>: PASS|FAIL|INVALID` line per case. The run ends
with "END N verdicts, all PASS" (exit 0), "END FAIL" when a verdict is FAIL, or "END incomplete" when one is
INVALID or the run was cut off (both exit 1). The learned closed end is kept
in a JSON file next to OUT, so a later run starts from it. Boot cases read the boot over serial, with
the ESPHome hardware test skill's serial_capture.py; `restart` does too when it is given. `view` prints one case's timeline from OUT.

Cases (recipes.md, "Security+ 2.0 with a fake opener and encoder", says what each checks):
  calib, calibrev       reset the calibration and learn both ends (count up / down while opening)
  m1                    Open answered STOPPED with no move
  c1-c4, c6             A80 (Open, Close 80 ms later) with encoder steps around the opener's STOPPED
  c5a, c5b              A80 with no calibration / only the closed end learned
  c6, bootrealrev       need calibrev; bootreal and boot3x need calib, boot7x calibrev
  c7, c7s, c9, c9s      the opener reports CLOSED a step (c9: 3 steps) before the encoder's last step
  c8a, c8b              boot onto the opener's STOPPED at / 3 steps off the closed end
  bootold, bootreal, bootrealrev, boot<bits><a|b|c|o>
                        boot onto STOPPED with a saved count, then an A80 once the 45 s capture ends
  sanity, closed, query, restart, sleep<S>
"""

import argparse
import asyncio
import contextlib
import json
from pathlib import Path
import re
import subprocess
import sys
import time

from _api import NO_GOODBYE, RunFailed, connect, end_line, execute, log_text
from aioesphomeapi import (
    APIConnectionError,
    BinarySensorInfo,
    ButtonInfo,
    CoverInfo,
    LogLevel,
    SelectInfo,
    SensorInfo,
    SwitchInfo,
)

NAMES = {
    0x080: "GET_STATUS",
    0x081: "STATUS",
    0x0A0: "TTC_GET_STATE",
    0x0A1: "TTC_STATE",
    0x18C: "LOCK",
    0x280: "DOOR",
    0x281: "LIGHT",
    0x284: "MOTOR_ON",
    0x285: "MOTION",
    0x307: "GET_PAIRED",
    0x308: "PAIRED",
    0x400: "TTC_GET_LIMIT",
    0x401: "TTC_LIMIT",
    0x409: "TTC_GET_COUNTDOWN",
    0x40A: "TTC_COUNTDOWN",
    0x48B: "GET_OPENINGS",
    0x48C: "OPENINGS",
}
DOOR_ACTION = {0: "CLOSE", 1: "OPEN", 2: "TOGGLE", 3: "STOP"}
# Door nibbles, as the fake's actions take them
DOOR = {0: "UNKNOWN", 1: "OPEN", 2: "CLOSED", 3: "STOPPED", 4: "OPENING", 5: "CLOSING"}
OPEN, CLOSED, STOPPED, OPENING, CLOSING = 1, 2, 3, 4, 5
# the door nibbles report() and set_door() take
DOOR_STATES = (OPEN, CLOSED, STOPPED, OPENING, CLOSING)
# the fake's timing setters take 0 to this many ms
MAX_MS = 600000


def bad_fake_value(name: str, values: dict) -> str | None:
    """Why a fake action's value is out of the range the fake takes, or None."""
    if name in ("report", "set_door") and values.get("door") not in DOOR_STATES:
        return f"{name}: door {values.get('door')!r} is not 1-5"
    if name == "set_early_stop_reply" and values.get("door") not in (CLOSED, STOPPED):
        return f"{name}: door {values.get('door')!r} is not 2 or 3"
    if name.endswith("_ms") and not (
        isinstance(values.get("ms"), int) and 0 <= values["ms"] <= MAX_MS
    ):
        return f"{name}: {values.get('ms')!r} is not 0 to {MAX_MS} ms"
    return None


# name: (steps off the bottom before the opener's STOPPED, steps after it, ratgdo keeps CLOSED)
A80_CASES = {
    "c1": (0, 0, True),
    "c2": (1, 0, True),
    "c3": (3, 0, False),
    "c4": (0, 3, False),
}
# c6 runs c2, c4 and c3 with the closed end at the top of the count (after calibrev)
C6 = (("c6-2", 1, 0, True), ("c6-4", 0, 3, False), ("c6-3", 3, 0, False))
# name: (steps the CLOSED report comes early, gaps of the steps after it in ms, A80 before ratgdo's status read)
EARLY_CLOSED_CASES = {
    "c7": (1, (0, 600), True),
    "c7s": (1, (0, 600), False),
    "c9": (3, (300, 500, 800), True),
    "c9s": (3, (300, 500, 800), False),
}
SIMPLE = {
    "sanity",
    "calib",
    "calibrev",
    "m1",
    "c5a",
    "c5b",
    "closed",
    "query",
    "restart",
}
# Log lines `view` keeps from the ratgdo side
VIEW_KEEP = (
    "Door state=",
    "Door never left",
    "Encoder shows",
    "Encoder: step=",
    "Encoder stopped",
    "boundary",
    "reverse_encoder",
    "Removing queued",
    "did not answer",
    "not moving",
    "Report predates",
    "Manually",
    "Collision",
)
BOOT_LINES = re.compile(
    r"Door state=|Door never left|STATUS|Encoder|Sync|boundary|calibration|everse|nibble=3|\[[WE]\]\["
    r"|Log initialized|Encode rolling|received rolling|cmd="  # for lost_replies.py
)
# set_saved_encoder's write, or read_saved_encoder's read of ratgdo's own save
SAVED_PREF = re.compile(
    r"(saved|read) encoder pref min=(-?\d+) max=(-?\d+) last=(-?\d+) min_cal=(\d+) max_cal=(\d+) ok=(\d)"
)
# ratgdo's setup_encoder_sensor() boot line with the calibration it restored from preferences
LOADED_CAL = re.compile(
    r"Encoder: loaded cal min=(-?\d+) max=(-?\d+) last=(-?\d+) min_cal=(\d+) max_cal=(\d+)"
)
# ratgdo's `Encoder: CLOSED boundary snapped to 0 (min=0 max=119)` (or OPEN, or extended)
BOUNDS = re.compile(
    r"boundary (?:snapped|extended) to -?\d+ \(min=(-?\d+) max=(-?\d+)\)"
)
# min_cal flag bits (#802): bit 0 the end is calibrated, bit 1 the direction is known, bit 2 reverse
CAL_END, CAL_DIR_KNOWN, CAL_REVERSE = 1, 2, 4
# the counts between the ends after a full travel: Enc fwd / Enc back send 120 cycles, soft stop included
FULL_TRAVEL = 120
# DUT uptime (s) past safe_mode's boot success (60 s) and the preference save up to 60 s later: bursts during it
# lose steps
SETTLED_UPTIME = 125


# restore_fake's step that turns the fake's door answers back on
AUTO_ON = ("set_auto", {"enabled": True})
# Cases that only set something up and give no verdict
HELPER = re.compile(r"query|restart|sleep.*")
CASE_END_WAIT = 5  # seconds for the fake's last line of a case


class SetupError(Exception):
    """The bench could not be set up for a case: the case is INVALID, not FAIL."""


def parse_packet(text: str) -> tuple[int, int, int] | None:
    """(rolling code, command, data) of ratgdo's `Encode rolling=...` or `received rolling=...` line."""
    m = re.search(r"rolling=([0-9a-f]+) fixed=([0-9a-f]+) data=([0-9a-f]+)", text)
    if not m:
        return None
    rolling, fixed, data = (int(x, 16) for x in m.groups())
    return rolling, ((fixed >> 24) & 0xF00) | (data & 0xFF), data


def decode_tx(text: str) -> str | None:
    """ratgdo's `Encode rolling=... fixed=... data=...` line as `rc=<n> DOOR OPEN press` and the like."""
    if not (packet := parse_packet(text)):
        return None
    rolling, cmd, data = packet
    nibble, byte1 = (data >> 8) & 0xF, (data >> 16) & 0xFF
    name = NAMES.get(cmd, hex(cmd))
    if cmd == 0x280:
        press = "press" if byte1 & 1 else "release"
        name += f" {DOOR_ACTION.get(nibble, nibble)} {press}"
    return f"rc={rolling} {name}"


def decode_rx(text: str) -> str | None:
    """ratgdo's `cmd=081 (STATUS) byte2=.. byte1=.. nibble=2` line as `STATUS door=CLOSED`."""
    m = re.search(
        r"cmd=([0-9a-f]+) \((\w+)\) byte2=([0-9a-f]+) byte1=([0-9a-f]+) nibble=([0-9a-f])",
        text,
    )
    if not m:
        return None
    if int(m[1], 16) == 0x081:
        nibble = int(m[5], 16)
        return f"{m[2]} door={DOOR.get(nibble, nibble)}"
    return m[2]


def parse_bounds(text: str) -> list[int] | None:
    """[min, max] from ratgdo's boundary snapped / extended line."""
    m = BOUNDS.search(text)
    return [int(m[1]), int(m[2])] if m else None


def closed_end_of(cal: list[int], closed_dir: int) -> int:
    """The closed end of a calibrated [min, max]: min, or max after calibrev (closed_dir -1)."""
    return cal[0] if closed_dir == 1 else cal[1]


def known_min_cal(closed_dir: int, old: bool = False) -> int:
    """The min_cal byte ratgdo saves once calibrated with the direction learned (old: a pre-#802
    control, which saves the end bit alone)."""
    if old:
        return CAL_END
    return CAL_END | CAL_DIR_KNOWN | (CAL_REVERSE if closed_dir == -1 else 0)


# ratgdo received the opener's STOPPED
STOPPED_RX = r"cmd=081 .*nibble=3"
# ratgdo received the opener's CLOSED (a `Door state=CLOSED` can come from the encoder alone)
CLOSED_RX = r"cmd=081 .*nibble=2"


def count_after(start: int, n: int, direction: int) -> int:
    """ratgdo's count after `n` steps of the fake encoder in `direction` (dir 1 counts down)."""
    return start - n * direction


def early_closed_targets(
    closed_end: int, closed_dir: int, early: int, settling: int
) -> tuple[int, int, int]:
    """(open end, count at the early CLOSED report, count after the settling steps) of c7 / c9.

    calib opens with dir -1 and counts up to 119; calibrev counts down to -119.
    """
    top = count_after(closed_end, 119, -closed_dir)
    before = count_after(closed_end, early, -closed_dir)
    return top, before, count_after(before, settling, closed_dir)


def first_index(events: list, since: int, tag: str, pat: str) -> int | None:
    return next(
        (
            i
            for i in range(since, len(events))
            if events[i][1] == tag and re.search(pat, events[i][3])
        ),
        None,
    )


def steps_landed(events: list, since: int, want: int, before_stopped: bool) -> bool:
    """Did ratgdo count to `want` before (or after) it received the opener's STOPPED?"""
    rx = first_index(events, since, "A", STOPPED_RX)
    step = first_index(events, since, "A", rf"Encoder: step={want} ")
    if rx is None or step is None:
        return False
    return step < rx if before_stopped else step > rx


def required_closed_dir(case: str) -> int | None:
    """The calibration direction a case needs: c6 and bootrealrev after calibrev, bootreal after calib,
    boot<bits> with the direction-known bit after the calib its reverse bit names."""
    if case in ("c6", "bootrealrev"):
        return -1
    if case == "bootreal":
        return 1
    m = re.fullmatch(r"boot(\d)[abco]", case)
    if m and int(m[1]) & CAL_DIR_KNOWN:
        return -1 if int(m[1]) & CAL_REVERSE else 1
    return None


# the fake's `RX rc=.. id=.. DOOR OPEN release` line
FAKE_RELEASE = re.compile(r"RX rc=(\d+) id=([0-9a-f]+) DOOR (\w+) release\b")


def unreleased_presses(events: list, since: int = 0) -> list[str]:
    """The fake's decoded door presses with no release of the same action and client id after them."""
    held = []
    for _, tag, _, text in events[since:]:
        if tag != "B":
            continue
        if m := re.search(r"RX rc=(\d+) id=([0-9a-f]+) DOOR (\w+) press\b", text):
            held.append(m.groups())
        elif m := FAKE_RELEASE.search(text):
            press = next((h for h in held if h[1:] == m.groups()[1:]), None)
            if press:
                held.remove(press)
    return [f"{action} rc={rc}" for rc, _, action in held]


def unpaired(events: list, since: int = 0) -> bool:
    """Did the fake log a DOOR release with no matching press, a press while one was held, a press
    never released, or another packet between a press and its release?"""
    return any(tag == "B" and "UNPAIRED" in text for _, tag, _, text in events[since:])


# the fake logs skips over its 2-byte preamble allowance; reset noise stays under this, a lost header
# leaves the packet's other 16 bytes
RX_SKIP_LOST = 8


def fake_rx_lost(events: list, since: int = 0) -> bool:
    """Did the fake drop a packet it could not decode, lose a header or overflow its RX buffer?"""
    for _, tag, _, text in events[since:]:
        if tag != "B":
            continue
        if re.search(r"RX decode failed|RX partial packet|RX overflow", text):
            return True
        m = re.search(r"RX skipped (\d+) bytes", text)
        if m and int(m[1]) >= RX_SKIP_LOST:
            return True
    return False


def fake_tx_lost(events: list, since: int = 0) -> bool:
    """Did the fake fail to send or schedule a packet, hold one back on a busy line, or the DUT's
    obstruction fake log an error?"""
    return any(
        (
            tag == "B"
            and re.search(
                r"encode failed|TX failed|event queue full|held back \d+ ms by a busy line"
                r"|spec rejected|: (?:door )?-?\d+ rejected",
                text,
            )
        )
        or (tag == "A" and "[E][obstfake" in text)
        for _, tag, _, text in events[since:]
    )


def log_level_dropped(events: list, since: int = 0) -> bool:
    """Did the DUT's Log level leave Verbose after `since` while its connection was settled? States
    from a drop or restart until the driver's Verbose restore belong to the reboot, not a drop."""
    settled = True
    for i, (_, tag, kind, text) in enumerate(events):
        if tag != "A":
            continue
        if kind == "API" and text.startswith(("connection lost", "restarting")):
            settled = False
        elif kind == "ST" and text.startswith("sel:Log level "):
            if text == "sel:Log level Verbose":
                settled = True
            elif settled and i >= since:
                return True
    return False


def checked_verdict(
    ok: bool | None, events: list, since: int, dut_verbose: bool
) -> tuple[bool | None, str]:
    """ok as the run's evidence allows: INVALID on a log gap, FAIL on a press / release pairing break."""
    if ok is None:
        return None, ""
    if connection_lost(events, since):
        # the log has a gap: absent presses prove nothing
        return None, " (an API connection dropped during the case; rerun it)"
    if not dut_verbose:
        return (
            None,
            " (the DUT's Log level was not Verbose: its presses are not logged)",
        )
    if log_level_dropped(events, since):
        return (
            None,
            " (the DUT's Log level left Verbose during the case: presses may be missing)",
        )
    if fake_rx_lost(events, since):
        # a lost press or release: the fake's answers and the pairing prove nothing
        return None, " (the fake lost a packet it could not decode)"
    if void := next((t for _, _, _, t in events[since:] if "VOID: " in t), None):
        return None, f" (a stimulus did not happen as asked: {void})"
    if fake_tx_lost(events, since):
        # the fake's side of the exchange did not go out as planned
        return None, " (the fake could not send or schedule a packet on time)"
    both = press_check_since(events, since)
    if both is not None and door_presses(events, both) != fake_presses(events, both):
        # a DUT log line lost with the connection up: a missing press would read as none sent
        return (
            None,
            " (the DUT's and the fake's door presses differ: a log line was lost)",
        )
    if unpaired(events, since):
        return False, " (UNPAIRED press / release at the fake)"
    if held := unreleased_presses(events, since):
        # the fake's own check waits out ratgdo's 10 s busy-line limit, past most verdicts
        return False, f" (the fake never saw {', '.join(held)} released)"
    return ok, ""


def uncalibrated_ok(
    a80_presses: list[str], shown: str | None, close_presses: list[str]
) -> bool:
    """c5a / c5b: the A80 sent only OPEN and STOP, CLOSED is shown and the HA Close sends nothing."""
    return (
        a80_presses == ["OPEN", "STOP"]
        and shown == "CLOSED"
        and "CLOSE" not in close_presses
        and "TOGGLE" not in close_presses
    )


def connection_lost(events: list, since: int = 0) -> bool:
    """Did either API connection drop (not this script's own disconnect) since `since`?"""
    return any(
        kind == "API" and "connection lost" in text
        for _, _, kind, text in events[since:]
    )


def parse_saved_pref(text: str, verb: str = "saved") -> dict[str, int] | None:
    """fake_encoder_esp32.yaml's `<verb> encoder pref min=.. max=.. last=.. min_cal=.. max_cal=.. ok=..` line."""
    m = SAVED_PREF.search(text)
    if not m or m[1] != verb:
        return None
    keys = ("min", "max", "last", "min_cal", "max_cal", "ok")
    return dict(zip(keys, map(int, m.groups()[1:]), strict=True))


def saved_direction_problem(
    saved: dict[str, int] | None,
    cal: list[int] | None,
    closed_dir: int,
    old: bool = False,
    ends_only: bool = False,
) -> str | None:
    """Why ratgdo's own save lacks the ends, both calibrated ends or the direction calib asked for, or
    None. old: a pre-#802 control; ends_only: a boot case wrote the bits."""
    if saved is None or not saved["ok"]:
        return f"ratgdo's saved calibration could not be read ({saved})"
    if [saved["min"], saved["max"]] != cal:
        return f"ratgdo saved ends {[saved['min'], saved['max']]}, not {cal}"
    if ends_only:
        return None
    if not saved["max_cal"] & CAL_END:
        return (
            f"ratgdo saved max_cal {saved['max_cal']}: the upper end is not calibrated"
        )
    want = known_min_cal(closed_dir, old)
    if saved["min_cal"] != want:
        return f"ratgdo saved min_cal {saved['min_cal']}, not {want}: " + (
            "not a pre-#802 save"
            if old
            else "its reverse_encoder does not match the steps"
        )
    return None


def read_pref(events: list, since: int) -> dict[str, int] | None:
    """The first `read encoder pref` line from the DUT since `since`."""
    return next(
        (
            pref
            for _, tg, _, x in events[since:]
            if tg == "A" and (pref := parse_saved_pref(x, "read"))
        ),
        None,
    )


def parse_loaded_cal(lines: list[str]) -> dict[str, int] | None:
    """The last `Encoder: loaded cal min=.. max=.. last=.. min_cal=.. max_cal=..` in a boot capture."""
    keys = ("min", "max", "last", "min_cal", "max_cal")
    for line in reversed(lines):
        if m := LOADED_CAL.search(line):
            return dict(zip(keys, map(int, m.groups()), strict=True))
    return None


def loaded_cal_problem(
    lines: list[str],
    want: dict[str, int] | None,
    last: int | None = None,
    old: bool = False,
) -> str | None:
    """Why the boot did not restore a calibration (or not `want`, the values written; or ratgdo's own
    save not at `last`, or with the direction bit when `old`), or None."""
    got = parse_loaded_cal(lines)
    if got is None:
        return "no `Encoder: loaded cal` boot line: no saved calibration was restored"
    if want is not None and got != want:
        return f"restored calibration {got} is not the one written {want}"
    if last is not None and got["last"] != last:
        return f"restored count {got['last']} is not the closed end {last}"
    if old and got["min_cal"] & CAL_DIR_KNOWN:
        return f"restored min_cal {got['min_cal']} has the direction bit: not a save from before #802"
    return None


def needs_full_cal(case: str) -> bool:
    """Cases that need ratgdo's calibration with the direction known, as calib leaves it."""
    return (
        case in A80_CASES
        or case in EARLY_CLOSED_CASES
        or case in ("c6", "m1", "c8a", "bootreal", "bootrealrev")
    )


def boot_states(lines: list[str]) -> list[str]:
    """ratgdo's `Door state=` changes in captured serial lines."""
    return [
        re.search(r"Door state=(\w+)", line)[1]
        for line in lines
        if "Door state=" in line and "[ratgdo:" in line
    ]


def boot_capture_ok(returncode: int | None, lines: list[str]) -> bool:
    """Did serial_capture.py exit cleanly and catch one boot, with at least one of ratgdo's door states?"""
    boots = sum(
        "Log initialized" in line for line in lines
    )  # lost_replies.py needs the line
    return returncode == 0 and boots == 1 and bool(boot_states(lines))


def door_presses(events: list, since: int = 0) -> list[str]:
    """The door actions ratgdo sent (each press once; its release is not counted)."""
    out = []
    for _, tag, kind, text in events[since:]:
        # a boot capture repeats what the API log has
        if tag == "A" and kind != "SERIAL" and "Encode rolling" in text:
            decoded = decode_tx(text) or ""
            if " DOOR " in decoded and decoded.endswith(" press"):
                out.append(decoded.split("DOOR ")[1].split()[0])
    return out


# the fake's `RX rc=.. id=.. DOOR OPEN press` line for each door press it decoded
FAKE_PRESS = re.compile(r"RX rc=\d+ id=[0-9a-f]+ DOOR (\w+) press\b")


def fake_presses(events: list, since: int = 0) -> list[str]:
    """The door actions the fake decoded (each press once), to check door_presses against."""
    return [
        m[1]
        for _, tag, _, text in events[since:]
        if tag == "B" and (m := FAKE_PRESS.search(text))
    ]


def press_check_since(events: list, since: int) -> int | None:
    """Where the DUT's and the fake's press lists cover the same time: `since`, or after a restart in the
    window the DUT's Log level back at Verbose (None if it never came back)."""
    start = since
    for i, (_, tag, kind, text) in enumerate(events[since:], since):
        if tag != "A":
            continue
        if kind == "API" and text.startswith("restarting"):
            start = None
        elif start is None and kind == "ST" and text == "sel:Log level Verbose":
            start = i + 1
    return start


def door_states(events: list, since: int = 0) -> list[str]:
    """ratgdo's `Door state=` changes."""
    return [
        re.search(r"Door state=(\w+)", text)[1]
        for _, tag, _, text in events[since:]
        if tag == "A" and "Door state=" in text and "[ratgdo:" in text
    ]


def last_door_state(events: list, since: int, cover: str) -> str | None:
    """ratgdo's last `Door state=` since `since` (the last restart or reconnect), else the cover's
    OPEN. None at the closed end: the cover shows STOPPED there the same as CLOSED."""
    states = door_states(events, since)
    if states:
        return states[-1]
    if cover.startswith("pos=1.000 op=IDLE"):
        return "OPEN"
    return None


def closed_after_report(
    events: list, state_since: int, since: int, cover: str, received: bool
) -> bool:
    """Is ratgdo CLOSED after the fake's CLOSED report at `since`? ratgdo logs only changes, so with no
    `Door state=` since a reconnect, a received report it did not drop leaves it CLOSED."""
    state = last_door_state(events, state_since, cover)
    if state is not None:
        return state == "CLOSED"
    return (
        received
        and cover.startswith("pos=0.000 op=IDLE")
        and not any(
            tag == "A" and "Dropping protocol state" in text
            for _, tag, _, text in events[since:]
        )
    )


def a80_ok(
    keep_closed: bool,
    presses: list[str],
    *,
    shown: str | None,
    shown_after_report: str | None,
    after_steps: int,
    never_left_log: bool,
    off_bottom_log: bool,
    stopped_logged: bool,
) -> bool:
    """Did an A80 case come out as the "never left CLOSED" mark intends?

    keep_closed: the door must stay CLOSED and only OPEN and STOP go out. With steps after the report:
    CLOSED at the report, then STOPPED once the count is off the bottom, and no Close. Off the bottom
    at the report: STOPPED, then the queued Close goes out and the door closes.
    """
    if keep_closed:
        return shown == "CLOSED" and presses == ["OPEN", "STOP"] and never_left_log
    if not stopped_logged or presses[:2] != ["OPEN", "STOP"]:
        return False
    if after_steps:
        return (
            shown_after_report == "CLOSED"
            and off_bottom_log
            and shown == "STOPPED"
            and presses == ["OPEN", "STOP"]
        )
    return presses[2:] in (["CLOSE"], ["TOGGLE"]) and shown in ("CLOSING", "CLOSED")


def m1_ok(shown: str | None, open_presses: list[str], close_presses: list[str]) -> bool:
    """m1: only the Open went out, CLOSED is shown, and the Close that follows sends nothing."""
    return (
        shown == "CLOSED"
        and open_presses == ["OPEN"]
        and "CLOSE" not in close_presses
        and "TOGGLE" not in close_presses
    )


def boot_a80_ok(want_closed: bool, presses: list[str], shown: str | None) -> bool:
    """The A80 after a boot: kept CLOSED sends only OPEN and STOP; from STOPPED the Close goes out and
    the door ends CLOSED."""
    if want_closed:
        return presses == ["OPEN", "STOP"] and shown == "CLOSED"
    return (
        presses[:2] == ["OPEN", "STOP"]
        and presses[2:] in (["CLOSE"], ["TOGGLE"])
        and shown == "CLOSED"
    )


def boot_case_args(name: str) -> dict:
    """Arguments of Run.boot_case for a boot case name.

    boot<bits><a|b|c|o>: a saved count at the closed end (a), one step in (b), two off (c) or at the
    open end (o), written with min_cal = bits; ratgdo must show CLOSED for a and b only when bits 0 (the
    end is calibrated) and 1 (the direction is known) are both set. c8b saves a count 3 steps off with
    the bits the run's calibration gives (min_cal None).
    """
    if name == "c8a":
        return {"off_steps": 0, "want_closed": True}
    if name == "c8b":
        # ratgdo saves the count only at an end, so the count off the bottom is written
        return {"off_steps": 3, "saved": True, "min_cal": None, "want_closed": False}
    if name in ("bootold", "bootreal", "bootrealrev"):
        return {
            "off_steps": 0,
            "a80_after": True,
            "want_closed": name.startswith("bootreal"),
        }
    m = re.fullmatch(r"boot(\d)([abco])", name)
    if not m:
        raise ValueError(name)
    bits = int(m[1])
    off = None if m[2] == "o" else "abc".index(m[2])
    return {
        "off_steps": off,
        "a80_after": True,
        "saved": True,
        "min_cal": bits,
        "want_closed": off is not None
        and off <= 1
        and bits & (CAL_END | CAL_DIR_KNOWN) == CAL_END | CAL_DIR_KNOWN,
    }


def saved_count(
    cal: list[int], closed_dir: int, off_steps: int | None
) -> tuple[int, int, int]:
    """(min, max, last) to save for a count `off_steps` from the closed end (None: the open end).

    closed_dir 1: the closed end is the low end of the count; -1 (after calibrev): the high end.
    """
    low, high = cal
    if off_steps is None:
        off_steps = high - low
    last = high - off_steps if closed_dir == -1 else low + off_steps
    return low, high, last


def beam_problem(st: dict[str, str]) -> str | None:
    """Why the DUT's beam is not clear at the run's start (the obstruction fake's boot errors are
    logged before the API connects), or None."""
    if st.get("switch:Beam clear") != "True":
        return f"the DUT's Beam clear switch is {st.get('switch:Beam clear')}, not on (templates/obstruction_fake_esp32.yaml)"
    if st.get("bin:Obstruction") != "False":
        return f"ratgdo's Obstruction sensor reads {st.get('bin:Obstruction')}, not clear: check the obstruction fake's boot log"
    return None


def check_cases(cases: list[str], serial: bool) -> None:
    """Stop before anything runs when a case name is unknown or a boot case has no serial capture."""
    for case in cases:
        if case in SIMPLE or case in A80_CASES or case in EARLY_CLOSED_CASES:
            continue
        if case == "c6" or re.fullmatch(r"sleep\d+(\.\d+)?", case):
            continue
        try:
            boot_case_args(case)
        except ValueError:
            raise SystemExit(f"unknown case {case!r}") from None
        if not serial:
            raise SystemExit(
                f"{case} reads the boot over serial: pass --serial-port and --capture"
            )


def case_timeline(lines: list[str], case: str, last: bool = False) -> list[str]:
    """One case from OUT, from its CASE mark to its VERDICT and the marks after it, both sides decoded."""
    starts = [
        i
        for i, line in enumerate(lines)
        if re.search(rf"H MARK CASE {re.escape(case)}( |$)", line)
    ]
    if not starts:
        raise SystemExit(f"no case {case}")
    # the case's verdict or a subcase's (c5a-up3-after, boot3b-a80)
    verdict = re.compile(rf"H MARK VERDICT {re.escape(case)}[-:]")
    verdicts = [i for i, line in enumerate(lines) if verdict.search(line)]
    a = starts[0]
    if last:
        # the last run starts at its first mark after the previous run's verdict
        prev = max((v for v in verdicts if v < starts[-1]), default=-1)
        a = next(s for s in starts if s > prev)

    def end_after(i: int) -> tuple[int, int]:
        """The verdict after line i, and the next case after it."""
        b = next((v for v in verdicts if v > i), len(lines) - 1)
        # the marks after the verdict (the HA Close that follows some cases), up to the next case
        c = next(
            (
                j
                for j in range(b + 1, len(lines))
                if " H MARK CASE" in lines[j] or "ensure_closed" in lines[j]
            ),
            len(lines),
        )
        return b, c

    def next_case(i: int) -> int:
        """The next CASE mark from line i, past the ensure_closed resets before it."""
        while i < len(lines) and " H MARK CASE" not in lines[i]:
            i += 1
        return i

    b, c = end_after(a)
    # a subcase that follows belongs to the case, with the reset before it
    while (n := next_case(c)) < len(lines) and re.search(
        rf"H MARK CASE {re.escape(case)}-", lines[n]
    ):
        b, c = end_after(n)
    t0 = float(lines[a].split()[0])
    out = []
    for line in lines[a:c]:
        parts = line.split(" ", 3)
        if len(parts) < 4:
            continue
        t, tag, kind, text = float(parts[0]), parts[1], parts[2], parts[3]
        shown = None
        if tag == "H":
            shown = "== " + text
        elif tag == "A" and "=> TX" in text:
            shown = "A TX " + text.split("=> TX ")[1]
        elif tag == "A" and "=> RX" in text:
            shown = "A RX " + text.split("=> RX ")[1]
        elif (
            tag == "A"
            and kind in ("LOG", "SERIAL")
            and (any(k in text for k in VIEW_KEEP) or re.search(r"\[[WE]\]\[", text))
        ):
            # drop a serial timestamp and the level, except W and E
            body = re.sub(r"^\[\d[\d:.]*\]", "", text)
            shown = "A    " + re.sub(r"^\[(?:[VDI]|VV)\](?=\[)", "", body)
        elif (
            tag == "A"
            and kind == "ST"
            and text.startswith(("cover:", "sensor:Encoder"))
        ):
            shown = "A ST " + text
        elif tag == "B" and "fake_secplus2" in text:
            shown = "B    " + text.split("]: ", 1)[-1]
        if shown:
            out.append(f"{t - t0:7.3f}  {shown}")
    return out


class Dev:
    """One device's API connection: entities by kind and name, its log and its states into the run."""

    KINDS = {
        CoverInfo: "cover",
        ButtonInfo: "btn",
        SelectInfo: "sel",
        SensorInfo: "sensor",
        BinarySensorInfo: "bin",
        SwitchInfo: "switch",
    }

    def __init__(self, run: "Run", tag: str, host: str, key: str | None):
        self.run, self.tag, self.host, self.key = run, tag, host, key
        self.c = None
        self.ent = {}
        self.keys = {}
        self.svc = {}
        self.st = {}
        self.connected = False
        self.said_goodbye = False  # the device closed the last connection itself
        self.closing = False  # set before this script's own disconnect
        self.reopening = None
        # False while ratgdo's Log level select is known not to be Verbose
        self.log_ok = True

    async def open(self, timeout: float = 60) -> None:
        self.closing = False
        self.c = await connect(self.host, self.key, timeout, on_stop=self.on_stop)
        try:
            ents, svcs = await self.c.list_entities_services()
            for e in ents:
                if kind := self.KINDS.get(type(e)):
                    self.ent[f"{kind}:{e.name}"] = e
                    self.keys[e.key] = f"{kind}:{e.name}"
            self.svc = {s.name: s for s in svcs}
            self.c.subscribe_states(self.on_state)
            self.c.subscribe_logs(self.on_log, log_level=LogLevel.LOG_LEVEL_VERBOSE)
        # BaseException: a reopen task cancelled here must not leave a second subscribed client
        except BaseException:
            self.closing = True
            with contextlib.suppress(Exception):
                await self.c.disconnect()
            raise
        self.connected = True

    async def verbose(self, timeout: float = 5) -> bool:
        """ratgdo's Log level select to Verbose, for the packet lines; True once its state reads Verbose."""
        # not Verbose until its state says so, also when this returns early or raises
        self.log_ok = False
        if "sel:Log level" not in self.ent:
            return False
        self.st.pop("sel:Log level", None)
        self.c.select_command(self.ent["sel:Log level"].key, "Verbose")
        end = time.time() + timeout
        while self.st.get("sel:Log level") != "Verbose" and time.time() < end:
            await asyncio.sleep(0.1)
        self.log_ok = self.st.get("sel:Log level") == "Verbose"
        return self.log_ok

    async def on_stop(self, expected: bool) -> None:
        self.connected, self.said_goodbye = False, expected
        # this script's own restart moved the window at its press: the boot's serial states come after
        if self.tag == "A" and not self.closing:
            self.run.state_since = len(self.run.events)
        # not `expected`: the device's own DisconnectRequest on a reboot sets it too, and that is followed
        if self.closing or (self.reopening and not self.reopening.done()):
            return
        # a Wi-Fi roam scan or a reboot drops the connection; follow the device back
        self.run.ev(self.tag, "API", "connection lost, reconnecting")
        self.reopening = asyncio.get_running_loop().create_task(self.reopen())

    async def reopen(self, timeout: float = 60) -> None:
        """Connect again until `timeout`; each failure goes into the run's log, never out of the task."""
        end = time.time() + timeout
        while True:
            await asyncio.sleep(1)
            try:
                await self.open(timeout=5)
            # connect() gives up with SystemExit; that must not end the run from a task
            except (Exception, SystemExit) as err:  # noqa: BLE001 - any failure is retried
                self.run.ev(self.tag, "API", f"reconnect failed: {err!r}")
                if time.time() >= end:
                    self.run.mark(
                        f"{self.tag}: gave up reconnecting after {timeout:.0f} s"
                    )
                    return
                continue
            try:
                verbose = self.tag != "A" or await self.verbose()
            except Exception as err:  # noqa: BLE001 - dropped before select_command went out
                self.run.ev(self.tag, "API", f"Log level select failed: {err!r}")
                verbose = False
            if not self.connected:
                # dropped again while Verbose was set: on_stop left it to this task
                self.run.ev(self.tag, "API", "connection lost again, reconnecting")
                if time.time() >= end:
                    self.run.mark(
                        f"{self.tag}: gave up reconnecting after {timeout:.0f} s"
                    )
                    return
                continue
            if not verbose:
                # log_ok is False: every verdict from here is INVALID
                self.run.ev(self.tag, "API", "reconnected, Log level not Verbose")
                return
            self.run.ev(self.tag, "API", "reconnected")
            return

    async def restart(self) -> bool:
        """Press Restart and connect again once the device is back; whether it closed the connection itself."""
        await self.require_connected("button Restart")
        if self.tag == "A":
            # no reply to an earlier query may reach the restarting board
            since = len(self.run.events)
            await self.run.b.action("ratgdo_reset")
            if not await self.run.wait_for("B", "RATGDO RESET", 5, since=since):
                raise SetupError("the fake opener did not confirm ratgdo_reset")
        # the drop is this script's own: no reopen task may race the open() below
        self.closing = True
        if self.reopening and not self.reopening.done():
            self.reopening.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self.reopening
        # until verbose() below, Log level states are the reboot's (log_level_dropped)
        self.run.ev(self.tag, "API", "restarting, reconnecting")
        self.said_goodbye = False
        self.c.button_command(self.ent["btn:Restart"].key)
        if self.tag == "A":
            self.run.state_since = len(self.run.events)
        await asyncio.sleep(3)
        # read before this script's own disconnect, which looks the same
        said_goodbye = self.said_goodbye
        with contextlib.suppress(Exception):
            await self.c.disconnect()
        self.connected = False
        await asyncio.sleep(2)
        self.st = {}
        try:
            await self.open()
        except SystemExit as err:
            raise SetupError(
                f"{self.tag} did not come back after Restart: {err}"
            ) from None
        if not await self.verbose():
            raise SetupError(
                f"{self.tag}: Log level did not go to Verbose after Restart"
            )
        return said_goodbye

    async def wait_connected(self, timeout: float = 60) -> bool:
        end = time.time() + timeout
        while not self.connected and time.time() < end:
            await asyncio.sleep(0.5)
        return self.connected

    async def require_connected(self, what: str) -> None:
        if not await self.wait_connected():
            raise SetupError(f"{self.tag} not connected for {what}")

    def on_log(self, msg) -> None:
        self.run.ev(self.tag, "LOG", log_text(msg))

    def on_state(self, s) -> None:
        name = self.keys.get(s.key)
        if not name:
            return
        if name.startswith("cover:"):
            value = f"pos={s.position:.3f} op={s.current_operation.name}"
        elif hasattr(s, "state"):
            value = f"{s.state}"
        else:
            return
        if name == "sel:Log level":
            self.log_ok = value == "Verbose"
        if self.st.get(name) != value:
            self.st[name] = value
            self.run.ev(self.tag, "ST", f"{name} {value}")

    async def action(self, name: str, **values) -> None:
        if bad := bad_fake_value(name, values):
            raise ValueError(bad)
        await self.require_connected(f"action {name}")
        await execute(self.c, self.svc[name], values)

    async def button(self, name: str) -> None:
        await self.require_connected(f"button {name}")
        self.c.button_command(self.ent[f"btn:{name}"].key)

    async def cover(self, verb: str) -> None:
        await self.require_connected(f"cover {verb}")
        key = self.ent["cover:Door"].key
        if verb == "open":
            self.c.cover_command(key, position=1.0)
        elif verb == "close":
            self.c.cover_command(key, position=0.0)
        else:
            self.c.cover_command(key, stop=True)

    async def close(self) -> None:
        self.closing = True
        # a reopen started by on_stop must not connect again after the run ends
        if self.reopening and not self.reopening.done():
            self.reopening.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self.reopening
        with contextlib.suppress(Exception):
            await self.c.disconnect()


class Run:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        # Open for the whole run
        self.f = Path(args.out).open("a", buffering=1, encoding="utf-8")  # noqa: SIM115
        self.events = []
        self.a = Dev(self, "A", args.dut, args.key)
        # the DUT is a pre-#802 control: its saves carry no direction bits
        self.old = bool(getattr(args, "old_firmware", False))
        self.b = Dev(self, "B", args.fake, args.fake_key)
        self.closed_dir = (
            1  # steps dir toward the closed end (count down); -1 after calibrev
        )
        self.closed_end = None
        self.cal = None
        # [min, max] from ratgdo's last boundary snapped / extended line
        self.bounds = None
        # a boot case wrote a calibration without the direction bits calib leaves
        self.partial_cal = False
        self.waiters = []
        # events index of the DUT's last restart or reconnect: earlier door states are stale
        self.state_since = 0
        self.closed_at = -1  # event index where ensure_closed() last proved CLOSED
        self.verdicts = []  # (case, PASS|FAIL|INVALID) in order
        self.since = []  # for each verdict, the event that its checks start at
        # events index of a80_with_retry's latest try
        self.last_try = 0

    def ev(self, tag: str, kind: str, text: str) -> None:
        t = time.time()
        self.events.append((t, tag, kind, text))
        extra = ""
        if tag == "A" and kind in ("LOG", "SERIAL"):
            if "Encode rolling" in text:
                extra = "  => TX " + (decode_tx(text) or "?")
            elif "cmd=" in text and "byte2" in text:
                extra = "  => RX " + (decode_rx(text) or "?")
            elif bounds := parse_bounds(text):
                self.bounds = bounds
        self.f.write(f"{t:.3f} {tag} {kind} {text}{extra}\n")
        for w in list(self.waiters):
            if w[0] == tag and re.search(w[1], text):
                w[2].set()

    def statefile(self) -> Path:
        return Path(self.args.out).resolve().parent / f"secplus2-{self.a.host}.json"

    def load(self) -> None:
        """The learned ends from an earlier run. No file is a fresh bench (no closed end: run calib); a
        broken one is reported."""
        path = self.statefile()
        self.closed_end, self.closed_dir, self.cal = None, 1, None
        self.partial_cal = False
        if not path.exists():
            return
        try:
            d = json.loads(path.read_text(encoding="utf-8"))
            closed_end, closed_dir = d["closed_end"], d["closed_dir"]
            cal = d.get("cal")
            self.partial_cal = bool(d.get("partial_cal"))
        except (OSError, ValueError, KeyError, TypeError) as err:
            self.mark(
                f"WARNING: could not read {path} ({err!r}); no closed end, rerun calib (or calibrev)"
            )
            return
        self.closed_end, self.closed_dir, self.cal = closed_end, closed_dir, cal

    async def verify_cache(self) -> None:
        """Drop the cached ends unless the DUT's saved calibration still matches them."""
        if self.closed_end is None:
            return
        read_at = len(self.events)
        await self.a.action("read_saved_encoder")
        await self.wait_for("A", r"read encoder pref ", 5, since=read_at)
        problem = saved_direction_problem(
            read_pref(self.events, read_at),
            self.cal,
            self.closed_dir,
            self.old,
            ends_only=self.partial_cal,
        )
        if problem:
            self.mark(
                f"WARNING: the cached ends do not match the DUT ({problem}); rerun calib (or calibrev)"
            )
            self.drop_ends()

    def drop_ends(self) -> None:
        """Forget the learned ends: the cases that need them are INVALID until calib passes."""
        self.closed_end, self.cal, self.bounds = None, None, None
        self.save()

    async def restore_fake(self, *actions: tuple[str, dict]) -> None:
        """Put the fake's settings back; a failure is noted, so an error already raised keeps going."""
        for name, values in actions:
            try:
                await self.b.action(name, **values)
            except (SetupError, APIConnectionError) as err:
                self.mark(f"restoring the fake's {name} {values} failed: {err}")

    def sync_bounds(self) -> None:
        """Take the ends ratgdo snapped or extended since calib, and keep them for later runs."""
        if self.bounds is None or self.closed_end is None or self.bounds == self.cal:
            return
        self.cal = list(self.bounds)
        self.closed_end = closed_end_of(self.cal, self.closed_dir)
        self.mark(f"bounds now {self.cal}, closed end {self.closed_end}")
        self.save()

    def save(self) -> None:
        self.statefile().write_text(
            json.dumps(
                {
                    "closed_end": self.closed_end,
                    "closed_dir": self.closed_dir,
                    "cal": self.cal,
                    "partial_cal": self.partial_cal,
                }
            ),
            encoding="utf-8",
        )

    def mark(self, text: str) -> int:
        self.ev("H", "MARK", text)
        print(f"{time.strftime('%H:%M:%S')} {text}", flush=True)
        return len(self.events)

    async def wait_for(
        self, tag: str, pat: str, timeout: float, since: int | None = None
    ) -> bool:
        if since is not None and self.has(since, tag, pat):
            return True
        event = asyncio.Event()
        waiter = (tag, pat, event)
        self.waiters.append(waiter)
        try:
            await asyncio.wait_for(event.wait(), timeout)
            return True
        except TimeoutError:
            return False
        finally:
            self.waiters.remove(waiter)

    def has(self, since: int, tag: str, pat: str) -> bool:
        return any(
            tg == tag and re.search(pat, x) for _, tg, _, x in self.events[since:]
        )

    def presses(self, since: int) -> list[str]:
        return door_presses(self.events, since)

    def enc(self) -> int | None:
        try:
            return int(float(self.a.st.get("sensor:Encoder")))
        except (TypeError, ValueError):
            return None

    def cover(self) -> str:
        return self.a.st.get("cover:Door", "?")

    def last_state(self) -> str | None:
        state = last_door_state(self.events, self.state_since, self.cover())
        # a door already CLOSED when the run connected logs no `Door state=`; any change since would
        if state is None and self.closed_at >= self.state_since:
            return "CLOSED"
        return state

    def uptime(self) -> float | None:
        try:
            return float(self.a.st.get("sensor:Uptime"))
        except (TypeError, ValueError):
            return None

    async def wait_settled(self, timeout: float = 180) -> None:
        """Wait until the DUT's uptime is past safe_mode's boot-success save: bursts during it lose steps."""
        end = time.time() + timeout
        while not ((up := self.uptime()) or 0) >= SETTLED_UPTIME:
            if time.time() >= end:
                raise SetupError(
                    f"the DUT's uptime never passed {SETTLED_UPTIME} s (at {up})"
                )
            await asyncio.sleep(1)

    # ---- primitives
    async def steps(self, n: int, direction: int, period: int = 150) -> None:
        await self.a.action("steps", n=n, period_ms=period, dir=direction)

    async def a80(self) -> bool:
        """Open, then Close 80 ms later. False when the two commands reached ratgdo together (Wi-Fi
        delivered them in one burst, "Removing queued OPEN") and the Open never went out."""
        m = len(self.events)
        await self.a.cover("open")
        await asyncio.sleep(0.08)
        await self.a.cover("close")
        await asyncio.sleep(0.8)
        if self.presses(m)[:1] == ["OPEN"]:
            return True
        self.mark(
            f"A80 INVALID: presses {self.presses(m)} (Open and Close arrived together)"
        )
        return False

    async def ensure_closed(self) -> bool:
        """Back to a door at rest at the closed end: the count there, the fake CLOSED, ratgdo CLOSED."""
        await asyncio.sleep(1)
        if not await self.a.wait_connected():
            self.mark("ensure_closed: A not connected ok=False")
            return False
        await self.b.action("cancel_plan")
        await self.b.action("set_auto", enabled=True)
        await self.b.action("set_react_ms", ms=1000)
        target = self.closed_end
        moved_at = None  # events index before the last steps burst
        e = self.enc()
        if e is None and target is not None:
            # the sensor publishes only on a change (nan after a boot): a step out and back shows the count
            await self.steps(1, -self.closed_dir)
            await asyncio.sleep(0.5)
            moved_at = len(self.events)
            await self.steps(1, self.closed_dir)
            await asyncio.sleep(0.6)
            e = self.enc()
        if e is not None and target is not None and e != target:
            n = abs(e - target)
            moved_at = len(self.events)
            await self.steps(n, 1 if e > target else -1, 100)
            await asyncio.sleep(n * 0.1 + 0.5)
        since = len(self.events)
        await self.b.action("report", door=CLOSED)
        # nothing moved: no `Encoder stopped` to wait for
        stopped = moved_at is None or await self.wait_for(
            "A", r"Encoder stopped", 12, since=moved_at
        )
        await asyncio.sleep(2)
        received = await self.wait_for("A", CLOSED_RX, 3, since=since)
        ok = (
            received
            and stopped
            and closed_after_report(
                self.events, self.state_since, since, self.cover(), received
            )
            and (target is None or self.enc() == target)
        )
        if ok:
            self.closed_at = len(self.events)
        self.mark(
            f"ensure_closed: state={self.last_state()} enc={self.enc()} cover={self.cover()} "
            f"CLOSED received={received} stopped={stopped} ok={ok}"
        )
        return ok

    async def reset_closed(self) -> None:
        """ensure_closed() at a learned closed end, or the case is INVALID."""
        if self.closed_end is None:
            raise SetupError("no closed end; run calib (or calibrev) first")
        self.sync_bounds()
        if not await self.ensure_closed():
            raise SetupError("could not reset to CLOSED at the closed end")

    async def guarded(self, name: str, case) -> None:
        """Run case(); a SetupError, an API error or no verdict makes it INVALID, also when its verdict is
        already out: what was left of the case did not run."""
        m, before = len(self.events), len(self.verdicts)
        try:
            await case()
        except (SetupError, APIConnectionError) as err:
            if self.has(m, "H", rf"VERDICT {re.escape(name)}[ :]"):
                self.verdict(name, m, None, f"setup failed after the verdict ({err})")
            else:
                if not self.has(m, "H", rf"^CASE {re.escape(name)}( |$)"):
                    # failed before the case's mark: `view OUT name` needs one
                    self.mark(f"CASE {name} setup failed")
                self.verdict(name, m, None, f"({err})")
            if isinstance(err, APIConnectionError):
                # the command may have gone out: never resend it; later cases wait for the reconnect
                await asyncio.sleep(2)
                await self.a.wait_connected()
                await self.b.wait_connected()
        else:
            if len(self.verdicts) == before and not HELPER.fullmatch(name):
                self.verdict(name, m, None, "(the case gave no verdict)")

    def verdict(
        self,
        name: str,
        m: int,
        ok: bool | None,
        note: str = "",
        checks_since: int | None = None,
    ) -> None:
        """checks_since: where the run's validity checks start, when the case's setup precedes `m`."""
        since = m if checks_since is None else checks_since
        ok, why = checked_verdict(ok, self.events, since, self.a.log_ok)
        note += why
        word = "INVALID" if ok is None else "PASS" if ok else "FAIL"
        self.verdicts.append((name, word))
        self.since.append(since)
        self.mark(
            f"VERDICT {name}: {word} presses={self.presses(m)} states={door_states(self.events, m)} "
            f"enc={self.enc()} cover={self.cover()} {note}"
        )

    async def end_case(self, since: int, before: int) -> str | None:
        """End the fake's case: only now does it say that a press to miss never came. Whatever it logged as VOID:
        since event `since` spoils the verdicts from number `before` on. Returns what was wrong, or None."""
        at = len(self.events)
        why = None
        try:
            await self.b.action("cancel_plan")
            if not await self.wait_for("B", r"\bCASE OVER\b", CASE_END_WAIT, since=at):
                why = (
                    "the fake never logged CASE OVER; is it built from these templates?"
                )
        except (SetupError, APIConnectionError) as err:
            why = f"the fake never ended the case: {err}"
        for _, tag, _, text in self.events[since:]:
            if tag == "B" and "VOID: " in text:
                why = why or f"after its verdict: {text}"
        # What came in since then counts too, for each verdict up to where the next one's checks start
        ends = [*self.since[before + 1 :], len(self.events)]
        for i, end in zip(range(before, len(self.verdicts)), ends, strict=False):
            name, word = self.verdicts[i]
            if word == "INVALID":
                continue
            ok, note = checked_verdict(
                word == "PASS", self.events[:end], self.since[i], self.a.log_ok
            )
            now = "INVALID" if why or ok is None else "PASS" if ok else "FAIL"
            if now != word:
                self.verdicts[i] = (name, now)
                note = f"({why})" if why else f"after its verdict{note}"
                self.mark(f"VERDICT {name}: {now} {note}")
        return why

    async def a80_with_retry(self, name: str, label: str, reset) -> int | None:
        """Mark the case `name label` and run the A80, up to 4 tries; the event index of the valid try,
        or None. reset(attempt) sets the door up before each try."""
        for attempt in range(4):
            await reset(attempt)
            m = self.mark(f"CASE {name} {label} enc={self.enc()} try={attempt}")
            self.last_try = m
            if await self.a80():
                return m
            await asyncio.sleep(6)
        self.verdict(name, m, None, "the A80 never went out as Open, then Close")
        return None

    # ---- calibration
    async def calib(self, reverse: bool = False) -> bool:
        """Reset the calibration and learn both ends with a full open and a full close (count up while
        opening, or down with reverse). The steps start 0.3 s after the command, before the opener's
        OPENING, so ratgdo's direction check runs on them."""
        name = f"calib{'rev' if reverse else ''}"
        m = self.mark(f"CASE {name}")
        # before the reset: an INVALID here leaves ratgdo's ends and the run's as they were
        await self.wait_settled()
        # the reset drops the learned ends: until this passes, the cases that need them are INVALID
        self.drop_ends()
        await self.b.action("set_auto", enabled=True)
        await self.b.action("set_react_ms", ms=1000)
        await self.b.action("set_travel_ms", ms=12000)
        await self.a.button("Encoder Calibration Reset")
        await asyncio.sleep(2)
        if self.last_state() != "CLOSED":
            await self.b.action("report", door=CLOSED)
            await asyncio.sleep(2)
        await self.a.cover("open")
        await asyncio.sleep(0.3)
        await self.a.button("Enc fwd" if reverse else "Enc back")
        opened = await self.wait_for("A", r"Door state=OPEN\b", 20, since=m)
        await self.wait_for("A", r"boundary set|Encoder stopped", 15)
        await asyncio.sleep(4)
        close_at = len(self.events)
        await self.a.cover("close")
        await asyncio.sleep(0.3)
        await self.a.button("Enc back" if reverse else "Enc fwd")
        closed = await self.wait_for("A", r"Door state=CLOSED", 20, since=close_at)
        await self.wait_for("A", r"boundary set|Encoder stopped", 15)
        await asyncio.sleep(3)
        # ratgdo's own save carries the direction it learned (reverse_encoder)
        read_at = len(self.events)
        await self.a.action("read_saved_encoder")
        await self.wait_for("A", r"read encoder pref ", 5, since=read_at)
        saved = read_pref(self.events, read_at)
        closed_dir = -1 if reverse else 1
        txt = " ".join(
            x
            for _, tg, _, x in self.events[m:]
            if tg == "A" and ("boundary" in x or "reverse_encoder" in x)
        )
        ends = [int(e) for e in re.findall(r"boundary set to (-?\d+)", txt)]
        cal = [min(ends), max(ends)] if len(ends) == 2 else None
        at = self.enc()
        presses = self.presses(m)
        problem = saved_direction_problem(saved, cal, closed_dir, self.old)
        ok = (
            opened
            and closed
            and presses == ["OPEN", "CLOSE"]
            and cal is not None
            and cal[1] - cal[0] == FULL_TRAVEL
            and self.last_state() == "CLOSED"
            and at == closed_end_of(cal, closed_dir)
            and problem is None
        )
        # the verdict's checks too: a rejected calibration must not become the run's ends
        if checked_verdict(ok, self.events, m, self.a.log_ok)[0]:
            self.closed_dir, self.cal, self.closed_end = closed_dir, cal, at
            self.partial_cal = False
            self.save()
        self.verdict(
            name,
            m,
            ok,
            f"ends={ends} enc={at} opened={opened} closed={closed} "
            f"{problem or 'saved=' + str(saved)} | {txt[-300:]}",
        )
        return ok

    async def sanity(self) -> None:
        m = self.mark("CASE sanity")
        state = self.last_state()
        ok = None if state is None else state == "CLOSED"
        note = f"state={state} rx_status={self.has(0, 'A', 'STATUS')}"
        if state is None:
            # `restart` reconnects about 5 s after the press and can miss the boot's report
            note += " (no Door state logged since connect, and ratgdo logs one only on a change: a door move after connect logs one, so run `calib` or another door case first)"
        self.verdict("sanity", m, ok, note)

    def lost_steps(self, m: int, up_at: int, up: int, after: int) -> str:
        """Empty when the `up` steps landed before ratgdo heard STOPPED and the `after` steps after it;
        else why the case's stimulus is not what it claims."""
        if up and not steps_landed(self.events, m, up_at, True):
            return f"the {up} step(s) to {up_at} did not land before the STOPPED"
        after_at = count_after(up_at, after, -self.closed_dir)
        if after and not steps_landed(self.events, m, after_at, False):
            return f"the {after} step(s) to {after_at} did not land after the STOPPED"
        return ""

    # ---- the cases (from a calibrated CLOSED door at its closed end)
    async def a80_case(
        self, name: str, up_steps: int, keep_closed: bool, after_steps: int = 0
    ) -> None:
        """A80; `up_steps` steps off the bottom before the opener's STOPPED (about 1 s after the STOP),
        `after_steps` once the STOPPED has been shown."""
        m = await self.a80_with_retry(
            name,
            f"up={up_steps} after={after_steps} closed_dir={self.closed_dir}",
            lambda _attempt: self.reset_closed(),
        )
        if m is None:
            return
        up_at = count_after(self.closed_end, up_steps, -self.closed_dir)
        if up_steps:
            await self.steps(up_steps, -self.closed_dir, 120)
        if not await self.wait_for("A", STOPPED_RX, 6, since=m):
            self.verdict(name, m, None, "ratgdo never received the fake's STOPPED")
            return
        # a CLOSING within 2 s of the up steps runs ratgdo's direction check against them
        await self.b.action("set_react_ms", ms=3000)
        try:
            await asyncio.sleep(1.5)
            shown_after_report = self.last_state()
            if after_steps:
                await asyncio.sleep(1)
                await self.steps(after_steps, -self.closed_dir, 150)
                await asyncio.sleep(after_steps * 0.15 + 1.5)
            await asyncio.sleep(4)
            shown = self.last_state()
            lost = self.lost_steps(m, up_at, up_steps, after_steps)
            never = self.has(m, "A", "Door never left CLOSED")
            flip = self.has(m, "A", "Encoder shows the door off the bottom")
            ok = a80_ok(
                keep_closed,
                self.presses(m),
                shown=shown,
                shown_after_report=shown_after_report,
                after_steps=after_steps,
                never_left_log=never,
                off_bottom_log=flip,
                stopped_logged=self.has(m, "A", r"Door state=STOPPED"),
            )
            note = (
                f"shown_after_report={shown_after_report} shown_end={shown} "
                f"never_left_log={never} off_bottom_log={flip}"
            )
            flipped = self.has(m, "A", r"Auto-calibrated encoder direction")
            if flipped:
                note += " DIRECTION-FLIPPED"
                # the ends are for the old direction: drop them before anything below can raise
                self.drop_ends()
            if lost:
                ok, note = None, f"{lost} {note}"
            self.verdict(name, m, ok, note)
            if not keep_closed:
                # what a later Close from Home Assistant sends from the STOPPED shown
                m2 = self.mark(f"{name}: HA Close from the STOPPED")
                await self.b.action("set_auto", enabled=False)
                await self.a.cover("close")
                await asyncio.sleep(3)
                self.mark(f"{name}: Close sent {self.presses(m2)}")
        finally:
            await self.restore_fake(("set_react_ms", {"ms": 1000}), AUTO_ON)
        if flipped:
            self.mark(f"{name}: direction flipped during the case, recalibrating")
            if await self.ensure_closed():
                await self.calib(self.closed_dir == -1)
            else:
                self.mark(f"{name}: not recalibrated, the door did not reset to CLOSED")

    async def m1(self) -> None:
        """Open from Home Assistant; the opener answers STOPPED 1.5 s later with no move."""
        await self.reset_closed()
        m = self.mark("CASE m1 HA Open answered STOPPED at the bottom")
        await self.b.action("set_auto", enabled=False)
        try:
            await self.a.cover("open")
            released = await self.wait_for("B", r"DOOR OPEN release", 3, since=m)
            if released:
                await self.b.action("play", spec=f"1500:{STOPPED}")
            answered = (
                released
                and await self.wait_for("B", r"STATUS door=STOPPED sent", 4, since=m)
                and await self.wait_for("A", STOPPED_RX, 2, since=m)
            )
            await asyncio.sleep(3.5)
            shown = self.last_state()
            m2 = self.mark("m1: HA Close")
            await self.a.cover("close")
            await asyncio.sleep(3)
        finally:
            await self.restore_fake(AUTO_ON)
        open_presses = door_presses(self.events[:m2], m)
        close_presses = self.presses(m2)
        note = (
            f"shown={shown} open_presses={open_presses} close_presses={close_presses}"
        )
        if not answered:
            self.verdict(
                "m1",
                m,
                None,
                f"the Open never reached the fake or ratgdo never received its STOPPED {note}",
            )
            return
        self.verdict("m1", m, m1_ok(shown, open_presses, close_presses), note)

    async def uncalibrated_a80(self, name: str, up: int, after: int, setup) -> None:
        """A80 without a calibrated range: the opener's reports alone decide. setup() redoes the
        calibration state before each try, so each subcase starts from the same count. The steps go
        off the bottom in the direction ratgdo keeps through the calibration reset."""
        base = None

        async def reset(_attempt: int) -> None:
            nonlocal base
            await asyncio.sleep(1)
            await self.b.action("cancel_plan")
            await self.b.action("set_auto", enabled=True)
            await setup()
            since = len(self.events)
            await self.b.action("report", door=CLOSED)
            got = await self.wait_for("A", CLOSED_RX, 3, since=since)
            await asyncio.sleep(2)
            base = self.enc()
            if not got or self.last_state() != "CLOSED" or base is None:
                raise SetupError(
                    f"{name}: ratgdo not CLOSED with a count after the reset "
                    f"(CLOSED received={got} state={self.last_state()} enc={base})"
                )

        m = await self.a80_with_retry(
            name, f"up={up} after={after} (uncalibrated)", reset
        )
        if m is None:
            return
        up_at = count_after(base, up, -self.closed_dir)
        if up:
            await self.steps(up, -self.closed_dir, 120)
        if not await self.wait_for("A", STOPPED_RX, 6, since=m):
            self.verdict(name, m, None, "ratgdo never received the fake's STOPPED")
            return
        await self.b.action("set_react_ms", ms=3000)
        try:
            await asyncio.sleep(1.5)
            if after:
                await asyncio.sleep(1)
                await self.steps(after, -self.closed_dir, 150)
                await asyncio.sleep(after * 0.15 + 1.5)
            await asyncio.sleep(4)
            shown = self.last_state()
            m2 = self.mark(f"{name}: HA Close")
            await self.a.cover("close")
            await asyncio.sleep(3)
            a80_presses = door_presses(self.events[:m2], m)
            presses = self.presses(m2)
        finally:
            await self.restore_fake(("set_react_ms", {"ms": 1000}))
        ok = uncalibrated_ok(a80_presses, shown, presses)
        off = self.has(m, "A", "Encoder shows the door off the bottom")
        note = f"shown={shown} a80_presses={a80_presses} close_presses={presses} off_bottom_log={off}"
        if lost := self.lost_steps(m, up_at, up, after):
            ok, note = None, f"{lost} {note}"
        self.verdict(name, m, ok, note)

    async def calibration_reset(self) -> None:
        """Press Encoder Calibration Reset; the learned ends are gone until the next calib."""
        m = len(self.events)
        await self.a.button("Encoder Calibration Reset")
        self.closed_end, self.bounds = None, None
        self.save()
        if not await self.wait_for(
            "A", r"Encoder calibration and step counter cleared", 3, since=m
        ):
            raise SetupError("Encoder Calibration Reset not confirmed")
        await asyncio.sleep(1)

    async def one_end(self) -> None:
        """Only the closed end learned: reset, then a close the opener reports (the count down 120)."""
        m = self.mark("c5b setup: one end")
        await self.calibration_reset()
        await self.b.action("set_auto", enabled=False)
        try:
            await self.b.action("report", door=CLOSING)
            await asyncio.sleep(0.5)
            # toward the closed end in the direction ratgdo kept: count down, or up after calibrev
            await self.a.button("Enc fwd" if self.closed_dir == 1 else "Enc back")
            await asyncio.sleep(9)
            await self.b.action("report", door=CLOSED)
            await self.wait_for("A", r"boundary set|Encoder stopped", 15, since=m)
            await asyncio.sleep(3)
        finally:
            await self.restore_fake(AUTO_ON)
        txt = " ".join(
            x for _, tg, _, x in self.events[m:] if tg == "A" and "boundary" in x
        )
        self.mark(f"c5b setup: {txt} enc={self.enc()}")
        end, other = ("lower(min)", "upper(max)")
        if self.closed_dir == -1:
            end, other = other, end
        if f"initial {end} boundary set" not in txt or other in txt:
            raise SetupError(f"c5b did not learn the closed end ({end}) alone: {txt!r}")

    async def c5(self, case: str) -> None:
        """c5a (no calibrated end) or c5b (only the closed end), 3 steps off before, then after, the
        STOPPED; each subcase starts from a fresh calibration reset."""
        self.mark(f"CASE {case}")
        setup = self.calibration_reset if case == "c5a" else self.one_end
        for sub, up, after in (
            (f"{case}-up3-before", 3, 0),
            (f"{case}-up3-after", 0, 3),
        ):
            await self.guarded(
                sub,
                lambda n=sub, u=up, a=after: self.uncalibrated_a80(n, u, a, setup),
            )

    async def wait_enc(self, want: int, timeout: float = 8) -> bool:
        end = time.time() + timeout
        while time.time() < end and self.enc() != want:
            await asyncio.sleep(0.05)
        return self.enc() == want

    async def early_closed(
        self, name: str, early: int, gaps: tuple[int, ...], quick: bool
    ) -> None:
        """A close the opener reports CLOSED `early` steps above the closed end; the remaining steps (and
        one settling step past it) follow `gaps` ms apart. Then an A80: 0.5 s after the last step
        (quick), or after ratgdo's status read."""
        await self.reset_closed()
        await self.wait_settled()
        m0 = self.mark(
            f"CASE {name} setup: open, then a close the opener reports CLOSED {early} step(s) early"
        )
        await self.b.action("set_auto", enabled=False)
        try:
            up = -self.closed_dir
            top, before, settled = early_closed_targets(
                self.closed_end, self.closed_dir, early, len(gaps)
            )
            await self.b.action("report", door=OPENING)
            await asyncio.sleep(0.3)
            await self.a.action("burst", n=109, dir=up)
            await self.steps(10, up)
            if not await self.wait_enc(top):
                self.verdict(
                    name,
                    m0,
                    None,
                    f"the count never reached the top {top} (at {self.enc()})",
                )
                return
            await asyncio.sleep(0.3)
            await self.b.action("report", door=OPEN)
            await self.wait_for("A", r"Encoder stopped", 12)
            await asyncio.sleep(2)
            top = self.enc()
            if top is None:
                self.verdict(name, m0, None, "no encoder count at the open end")
                return
            n = abs(top - before)
            await self.b.action("report", door=CLOSING)
            await asyncio.sleep(0.3)
            await self.a.action("burst", n=n - 10, dir=self.closed_dir)
            await self.steps(10, self.closed_dir)
            reached = await self.wait_enc(before)
            await asyncio.sleep(0.1)
            since = len(self.events)
            await self.b.action("report", door=CLOSED)
        finally:
            await self.restore_fake(AUTO_ON)
        if not reached:
            self.verdict(
                name, m0, None, f"the count never reached {before} (at {self.enc()})"
            )
            return
        if not await self.wait_for("A", CLOSED_RX, 2, since=since):
            self.verdict(name, m0, None, "ratgdo never received the CLOSED report")
            return
        at_closed = self.enc()
        for gap in gaps:
            await asyncio.sleep(gap / 1000)
            await self.steps(1, self.closed_dir, 100)
        # the steps after the report end one past it (c7) or at the closed end (c9)
        if not await self.wait_enc(settled, 3):
            self.verdict(
                name,
                m0,
                None,
                f"the settling steps never reached {settled} (at {self.enc()})",
            )
            return
        await asyncio.sleep(0.5)
        if not quick:
            settled_at = len(self.events)
            await self.wait_for("A", r"Encoder stopped", 12)
            # ratgdo's status read after the settling step's motion goes out and is answered first
            await asyncio.sleep(10)
            query = first_index(
                self.events, settled_at, "A", r"Send command: GET_STATUS"
            )
            if (
                query is None
                or first_index(self.events, query, "A", r"cmd=081 ") is None
            ):
                self.verdict(
                    name,
                    m0,
                    None,
                    "ratgdo's status read after the settling steps did not go out or was not answered",
                )
                return
        self.mark(
            f"{name} setup: count at the CLOSED report {at_closed} (wanted {before}), "
            f"now {self.enc()}"
        )
        m = self.mark(f"CASE {name} A80 after the settling steps")
        if not await self.a80():
            self.verdict(name, m, None, "the A80 never went out as Open, then Close")
            return
        if not await self.wait_for("A", STOPPED_RX, 6, since=m):
            self.verdict(name, m, None, "ratgdo never received the fake's STOPPED")
            return
        await asyncio.sleep(5.5)
        shown = self.last_state()
        ok = shown == "CLOSED" and self.presses(m) == ["OPEN", "STOP"]
        never = self.has(m, "A", "Door never left CLOSED")
        # the setup's drops, fake losses and Log level count too; the presses are the A80's
        self.verdict(
            name, m, ok, f"shown={shown} never_left_log={never}", checks_since=m0
        )
        await self.wait_for("A", r"Encoder stopped", 12)
        await asyncio.sleep(1)
        # the settling steps may have snapped the closed end: keep ratgdo's ends for later cases and runs
        self.sync_bounds()

    async def capture_boot(self, name: str) -> tuple[int | None, list[str]]:
        """Restart the DUT under a 45 s serial capture; the boot lines go into the run as A SERIAL as they
        arrive.
        Returns serial_capture.py's exit code and the captured lines."""
        cap = (
            Path(self.args.out).resolve().parent
            / f"serial-{self.a.host}-{name}-{int(time.time())}.txt"
        )
        read = 0

        def ingest(final: bool = False) -> None:
            """The capture's new whole lines into the run now, so they keep their place in time."""
            nonlocal read
            if not cap.exists():
                return
            with cap.open("rb") as f:
                f.seek(read)
                data = f.read()
            end = len(data) if final else data.rfind(b"\n") + 1
            read += end
            for line in data[:end].decode(errors="replace").splitlines():
                if BOOT_LINES.search(line):
                    self.ev("A", "SERIAL", line)

        async def tail() -> None:
            while True:
                ingest()
                await asyncio.sleep(0.2)

        proc = subprocess.Popen(
            [
                sys.executable,
                self.args.capture,
                self.args.serial_port,
                "45",
                str(cap),
            ]
        )
        tailer = asyncio.get_running_loop().create_task(tail())
        try:
            await asyncio.sleep(2)
            await self.a.restart()
            while proc.poll() is None:
                await asyncio.sleep(1)
        finally:
            tailer.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await tailer
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            ingest(final=True)
            if proc.returncode == 0:
                self.ev("A", "SERIAL", "capture ended")  # for lost_replies.py
        lines = (
            cap.read_text(encoding="utf-8", errors="replace").splitlines()
            if cap.exists()
            else []
        )
        return proc.returncode, lines

    async def boot_case(
        self,
        name: str,
        *,
        off_steps: int | None,
        want_closed: bool,
        a80_after: bool = False,
        saved: bool = False,
        min_cal: int | None = CAL_END,
    ) -> None:
        """The fake holds STOPPED silently; the DUT restarts and syncs onto it with the count `off_steps`
        from the closed end: saved by ratgdo itself, or written by set_saved_encoder with `saved`
        (min_cal None: the bits of the run's calibration, the direction known)."""
        if not saved and off_steps:
            raise SetupError(
                f"{name}: ratgdo saves its count only at an end, not {off_steps} off"
            )
        await self.reset_closed()
        self.mark(f"CASE {name} setup off_steps={off_steps} saved={saved}")
        if saved:
            if self.cal is None:
                raise SetupError("no calibrated range; run calib first")
            if min_cal is None:
                min_cal = known_min_cal(self.closed_dir)
            low, high, last = saved_count(self.cal, self.closed_dir, off_steps)
            # unknown bits on the DUT until the write and the boot that loads it are confirmed
            self.partial_cal = True
            self.save()
            await self.b.action("set_door", door=STOPPED)
            since = len(self.events)
            await self.a.action(
                "set_saved_encoder",
                mn=low,
                mx=high,
                last=last,
                min_cal=min_cal,
                max_cal=1,
            )
            await self.wait_for("A", r"saved encoder pref ", 5, since=since)
            got = next(
                (
                    pref
                    for _, tg, _, x in self.events[since:]
                    if tg == "A" and (pref := parse_saved_pref(x))
                ),
                None,
            )
            want = {
                "min": low,
                "max": high,
                "last": last,
                "min_cal": min_cal,
                "max_cal": 1,
                "ok": 1,
            }
            if got != want:
                raise SetupError(
                    f"set_saved_encoder not confirmed: got {got}, want {want}"
                )
            await asyncio.sleep(1.5)
            self.mark(
                f"{name}: saved min={low} max={high} last={last} min_cal={min_cal}"
            )
            written = {k: v for k, v in want.items() if k != "ok"}
        else:
            written = None
            if name == "bootold":
                # a save from before #802 boots without the direction bits
                self.partial_cal = True
                self.save()
            await self.b.action("set_door", door=STOPPED)
            # base_enc.yaml writes preferences once a minute
            self.mark(
                f"{name}: waiting 75 s for the preferences flush, enc={self.enc()}"
            )
            await asyncio.sleep(75)
        m = self.mark(f"CASE {name} restart")
        returncode, lines = await self.capture_boot(name)
        await self.b.action("set_auto", enabled=True)
        if not boot_capture_ok(returncode, lines):
            self.verdict(
                name,
                m,
                None,
                f"serial capture failed / not one full boot (exit={returncode}, lines={len(lines)})",
            )
            return
        own = None if saved else self.closed_end
        if problem := loaded_cal_problem(lines, written, own, name == "bootold"):
            self.verdict(name, m, None, problem)
            return
        if saved:
            # ratgdo booted with these bits: other bits leave it unfit for the cases calib sets up
            self.partial_cal = min_cal != known_min_cal(self.closed_dir)
            self.save()
        if not any(re.search(STOPPED_RX, line) for line in lines):
            self.verdict(
                name, m, None, "ratgdo never received the fake's STOPPED at boot"
            )
            return
        states = boot_states(lines)
        shown = states[-1]
        want = "CLOSED" if want_closed else "STOPPED"
        never = self.has(m, "A", "Door never left CLOSED")
        self.verdict(
            name,
            m,
            shown == want,
            f"shown={shown} want={want} never_left_log={never} boot_states={states}",
        )
        if a80_after:
            await self.guarded(f"{name}-a80", lambda: self.boot_a80(name, want_closed))

    async def boot_a80(self, name: str, want_closed: bool) -> None:
        """An A80 3 s after the boot capture ends (about 45 s after the restart; the closed mark loaded
        at boot holds until a move): a Close goes out only when ratgdo shows STOPPED."""
        await asyncio.sleep(3)

        async def reset(attempt: int) -> None:
            # a retry starts from the opener's STOPPED again, with the state the boot left
            if not attempt:
                return
            if sent := self.presses(self.last_try):
                # a Close alone moves the door: the closed mark loaded at boot is gone
                raise SetupError(
                    f"the collapsed A80 sent {sent}: the boot state is gone"
                )
            since = len(self.events)
            await self.b.action("report", door=STOPPED)
            got = await self.wait_for("A", STOPPED_RX, 3, since=since)
            await asyncio.sleep(3)
            want = "CLOSED" if want_closed else "STOPPED"
            if not got or self.last_state() != want:
                raise SetupError(
                    f"not back to the boot state after the collapsed A80 "
                    f"(STOPPED received={got} state={self.last_state()} want={want})"
                )

        m = await self.a80_with_retry(
            f"{name}-a80", "A80 after the boot onto STOPPED", reset
        )
        if m is None:
            return
        if not await self.wait_for("A", STOPPED_RX, 6, since=m):
            self.verdict(
                f"{name}-a80", m, None, "ratgdo never received the fake's STOPPED"
            )
            return
        await asyncio.sleep(5)
        shown = self.last_state()
        never = self.has(m, "A", "Door never left CLOSED")
        self.verdict(
            f"{name}-a80",
            m,
            boot_a80_ok(want_closed, self.presses(m), shown),
            f"shown={shown} never_left_log={never}",
        )

    async def run_case(self, case: str) -> None:
        need = required_closed_dir(case)
        why = None
        if need is not None and need != self.closed_dir:
            why = (
                f"(needs {'calibrev' if need == -1 else 'calib'} first: closed_dir {need}, "
                f"the run has {self.closed_dir})"
            )
        elif self.partial_cal and needs_full_cal(case):
            why = "(a boot case left ratgdo a calibration without the direction bits: run calib or calibrev first)"
        if case == "c6":
            # the parent mark `view OUT c6` finds; the subcases carry the verdicts
            self.mark("CASE c6")
        if why:
            for name in [c[0] for c in C6] if case == "c6" else [case]:
                self.verdict(name, self.mark(f"CASE {name}"), None, why)
            return
        if case == "c6":
            for name, up, after, keep in C6:
                await self.guarded(
                    name,
                    lambda n=name, u=up, a=after, k=keep: self.a80_case(n, u, k, a),
                )
        else:
            await self.guarded(case, lambda: self.one_case(case))

    async def one_case(self, case: str) -> None:
        if case == "sanity":
            await self.sanity()
        elif case in ("calib", "calibrev"):
            await self.calib(case == "calibrev")
        elif case in A80_CASES:
            up, after, keep = A80_CASES[case]
            await self.a80_case(case, up, keep, after)
        elif case == "m1":
            await self.m1()
        elif case in ("c5a", "c5b"):
            await self.c5(case)
        elif case in EARLY_CLOSED_CASES:
            early, gaps, quick = EARLY_CLOSED_CASES[case]
            await self.early_closed(case, early, gaps, quick)
        elif case == "query":
            await self.a.button("Query status")
            await asyncio.sleep(3)
        elif case == "restart":
            if self.args.serial_port:
                # lost_replies.py needs every boot over serial
                returncode, lines = await self.capture_boot(case)
                if not boot_capture_ok(returncode, lines):
                    raise SetupError(
                        f"serial capture failed / not one full boot (exit={returncode}, lines={len(lines)})"
                    )
            else:
                if not await self.a.restart():
                    raise SetupError(NO_GOODBYE)
                await asyncio.sleep(40)
        elif case == "closed":
            m = self.mark("CASE closed")
            learned = self.closed_end is not None
            ok = await self.ensure_closed()
            if not learned:
                ok, note = None, "(no closed end learned; count unchecked)"
            else:
                note = "" if ok else "(could not reset to CLOSED at the closed end)"
            self.verdict("closed", m, True if ok else None, note)
        elif case.startswith("sleep"):
            await asyncio.sleep(float(case[5:]))
        else:
            await self.boot_case(case, **boot_case_args(case))


async def run(args: argparse.Namespace) -> None:
    r = Run(args)
    try:
        r.mark("RUN START")  # capture_diff.py reads an appended file from its last one
        with end_line(r.mark):
            try:
                passed = await run_cases(r, args)
            finally:
                await r.a.close()
                await r.b.close()
        r.mark(f"END {passed} verdicts, all PASS")
    finally:
        r.f.close()


async def run_cases(r: Run, args: argparse.Namespace) -> int:
    await r.a.open()
    await r.b.open()
    missing = [
        name
        for name in ("steps", "burst", "set_saved_encoder", "read_saved_encoder")
        if name not in r.a.svc
    ]
    if "sensor:Uptime" not in r.a.ent:
        missing.append("sensor:Uptime")
    missing += [
        name
        for name in ("report", "set_door", "play", "ratgdo_reset")
        if name not in r.b.svc
    ]
    if missing:
        raise SystemExit(
            f"missing actions or entities {missing}: the DUT needs templates/fake_encoder_esp32.yaml, "
            "the fake templates/secplus2_fake_opener.yaml"
        )
    if "sel:Log level" not in r.a.ent:
        raise SystemExit(
            "the DUT has no Log level select: ratgdo's packet lines need it at Verbose"
        )
    if not await r.a.verbose():
        raise SystemExit("the DUT's Log level select did not go to Verbose")
    await asyncio.sleep(2)
    if problem := beam_problem(r.a.st):
        raise SystemExit(problem)
    r.load()
    await r.verify_cache()
    r.mark(f"START dut={args.dut} enc={r.enc()} cover={r.cover()} cases={args.cases}")
    return await run_list(r, args.cases)


async def run_list(r: Run, cases: list[str]) -> int:
    """The cases in order: how many verdicts, all PASS, or RunFailed; names the cases a cut-off run never finished."""
    since, before = len(r.events), len(r.verdicts)
    for i, case in enumerate(cases):
        try:
            await r.run_case(case)
            if len(r.verdicts) > before:
                await r.end_case(since, before)
                since, before = len(r.events), len(r.verdicts)
        except BaseException:
            r.mark(f"never finished: {' '.join(cases[i:])}")
            raise
    bad = [f"{name}={word}" for name, word in r.verdicts if word != "PASS"]
    # A helper after the last verdict has none that could carry what went wrong
    if HELPER.fullmatch(cases[-1]) and (why := await r.end_case(since, before)):
        bad.append(f"{cases[-1]}=INVALID ({why})")
    if bad:
        # INVALID proves nothing either way, so a run with no FAIL among its verdicts is incomplete
        failed = any(word == "FAIL" for _, word in r.verdicts)
        raise RunFailed(" ".join(bad), word="FAIL" if failed else "incomplete")
    if not r.verdicts:
        raise RunFailed("no case gave a verdict")
    return len(r.verdicts)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("run", help="run cases")
    p.add_argument("dut", help="the ratgdo build's host")
    p.add_argument("fake", help="the fake opener's host")
    p.add_argument("out", help="append the timeline to this file")
    p.add_argument("cases", nargs="+")
    p.add_argument(
        "--key", help="the ratgdo build's API encryption key, if it sets one"
    )
    p.add_argument("--fake-key", help="the fake opener's API encryption key")
    p.add_argument(
        "--old-firmware",
        action="store_true",
        help="the DUT is a pre-#802 control: calib accepts its save without direction bits",
    )
    p.add_argument(
        "--serial-port", help="the DUT's serial port, for boot cases and restart"
    )
    p.add_argument(
        "--capture",
        help="the ESPHome hardware test skill's scripts/serial_capture.py, for boot cases and restart",
    )
    v = sub.add_parser("view", help="print one case's timeline from OUT")
    v.add_argument("out")
    v.add_argument("case")
    v.add_argument("--last", action="store_true", help="the case's last run in OUT")
    args = parser.parse_args()
    if args.command == "view":
        lines = (
            Path(args.out).read_text(encoding="utf-8", errors="replace").splitlines()
        )
        print(f"#### {Path(args.out).name} {args.case}")
        print("\n".join(case_timeline(lines, args.case, args.last)))
        return
    if bool(args.serial_port) != bool(args.capture):
        p.error("--serial-port and --capture go together")
    check_cases(args.cases, bool(args.serial_port))
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
