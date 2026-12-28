"""Diff what two serial captures or timelines say, without their clocks.

  capture_diff.py A B --end REGEX [--only REGEX] [--mask REGEX ...] [--ms N]
                  [--proof ROW=REGEX ...]

Takes the lines --only matches and drops what differs between any two runs: colours, the capture's and the
scripts' timestamps, the source line number of the tag and the device's own `[millis]` at the start of a
message. Wi-Fi, safe_mode and slow-loop warnings are left out. Durations ("497 ms") count as equal within
--ms (50) of each other. --mask blanks more, such as an estimated position (`--mask 'pos=[0-9.]+'`). --end
names the line that a finished run logs last; a capture without it was cut off, so what it does not show
proves nothing. The drivers append their timelines: only the last run in a file counts (from the last `RUN START`, or
the last `===== START` when there is more than one), and one that
ended with END FAIL or END incomplete is refused. So is one with a `VOID:` line: a simulated opener logs it when it
could not do what the row asked.

The lines are compared row by row. A row starts at a `===== name` line (fk::mark()) or a `H MARK CASE name` line
(secplus2_encoder.py; the one its verdict follows). Both captures must have the same rows. A row ends at the next mark,
so put `===== SETUP` before what sets up the next one: its lines belong to no row and prove nothing.

Two rows whose stimulus never acted say the same: nothing. A row with no --only line is void unless it is a case that
passed or --proof shows its stimulus: `--proof 'beam=BEAM .*blocked'` wants a line that matches
`BEAM .*blocked` in every row whose name matches `beam`. Name one for each stimulus the rows send. A row with "restart"
or "reboot" in its name is void without a line of that boot, unless a --proof whose ROW names it too says what
proves it: `--proof 'restart=boots=2'`.

Exit 0 when the lines are the same, 1 when they differ, 2 when a capture is unreadable, empty or cut off, or a row
is void.
"""

import argparse
import difflib
from pathlib import Path
import re
import sys

from compare_code import fail

DEFAULT_ONLY = (
    r"Door state|Door action|Door never left|boundary|calibrat|loaded cal|Encoder stopped|Obstruction|"
    r"SNAP|PRESS|\[[WE]\]\["
)
NOISE = re.compile(r"\[wifi|\[safe_mode|\]: wifi |took a long time")
MS = re.compile(r"\b(\d+)(?= ms\b)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
# The clock of a capture or timeline, or secplus2_encoder.py's Unix time
STAMP = re.compile(r"^\s*(?:\[?\d\d:\d\d:\d\d(?:\.\d+)?\]?|\d{9,}\.\d{3}(?=\s))\s*")
# The capture's own clock behind it, in that script's SERIAL records
SERIAL_STAMP = re.compile(r"^([ABH] SERIAL )\[?\d\d:\d\d:\d\d(?:\.\d+)?\]?\s*")
VOID = re.compile(r"\bVOID: ")
NOT_PASSED = re.compile(r"\bEND (?:FAIL|incomplete)\b")
ROW = re.compile(r"===== (.+)|\bH MARK CASE (\S+)")
# Marks around the rows, not rows of their own
NOT_A_ROW = {"START", "SETUP", "END", "DONE"}
RESTART = re.compile("restart|reboot", re.IGNORECASE)
BOOT = re.compile(r"\brst:0x|Rebooting safely|setup\(\) finished")
RUN_START = re.compile(r"\bRUN START$")
ROWS_START = re.compile(r"===== START(?:\x1b\[0m)?$")
LINE_NUMBER = re.compile(r"(\[[A-Z]\]\[[\w.\-]+):\d+\]")
# The fake opener's preamble length: it varies by a few µs
PULSE = re.compile(r" pulse=\d+$")
MILLIS = re.compile(r"(\[[A-Z]\]\[[\w.\-]+\]:\s*)\[\d+\]\s*")


def normalize(line: str, masks: list[re.Pattern]) -> str:
    line = SERIAL_STAMP.sub(r"\1", STAMP.sub("", ANSI.sub("", line)))
    line = PULSE.sub("", MILLIS.sub(r"\1", LINE_NUMBER.sub(r"\1]", line)))
    for mask in masks:
        line = mask.sub("#", line)
    return line.rstrip()


def last_run(
    lines: list[str], mark: re.Pattern = RUN_START, first: int = 0
) -> list[str]:
    """The lines from the last start mark on, or all of them; the marks before number `first` do not count."""
    starts = [i for i, line in enumerate(lines) if mark.search(line)][first:]
    return lines[max(starts, default=0) :]


def counts(line: str, only: re.Pattern) -> bool:
    return bool(only.search(line) and not NOISE.search(line))


def split_rows(lines: list[str]) -> list[tuple[str, str | None, list[str]]]:
    """The capture in sections, one for each mark: its label, its row's name or None, and its lines."""
    marks: list[tuple[str, bool, list[str]]] = [("", False, [])]
    for line in lines:
        if m := ROW.search(ANSI.sub("", line)):
            marks.append(((m[1] or m[2]).strip(), bool(m[2]), []))
        else:
            marks[-1][2].append(line)
    sections, seen = [], []
    for name, is_case, body in marks:
        # Each case has one verdict; the marks of its set-up, a try before the last or a group of cases have none
        if (
            not name
            or name in NOT_A_ROW
            or (is_case and not any(f" H MARK VERDICT {name}: " in x for x in body))
        ):
            sections.append((name and f"{name}, no row", None, body))
        else:
            seen.append(name)
            sections.append((f"{name} #{seen.count(name)}", name, body))
    return sections


def check_row(path: Path, name: str, body: list[str], only, proofs) -> None:
    """Exits 2 when the row shows no sign of its stimulus."""
    named = [(which, proof) for which, proof in proofs if which.search(name)]
    wanted = [proof for _, proof in named]
    if (
        RESTART.search(name)
        and not any(RESTART.search(which.pattern) for which, _ in named)
        and not any(BOOT.search(line) for line in body)
    ):
        fail(f"{path}: row {name!r} is void, it names a restart and shows no boot")
    for proof in wanted:
        if not any(proof.search(line) for line in body):
            fail(f"{path}: row {name!r} is void, no line matches {proof.pattern!r}")
    # A case can look at the state alone: then the script's PASS is all it says
    passed = f" H MARK VERDICT {name}: PASS"
    if not wanted and not any(counts(x, only) or passed in x for x in body):
        fail(f"{path}: row {name!r} is void, it is empty and has no --proof")


def read(
    path: Path, only: re.Pattern, end: re.Pattern, masks, proofs
) -> tuple[list[str], list[str]]:
    """The capture's normalized lines, each with its row, and the rows; exits 2 when it cannot prove anything."""
    try:
        text = path.read_text(encoding="utf-8", errors="replace")
    except OSError as err:
        fail(f"{path}: {err.strerror}")
    # What comes before the first START is the boot of these rows
    lines = last_run(last_run(text.splitlines()), ROWS_START, 1)
    if not any(end.search(line) for line in lines):
        fail(f"{path}: cut off, no line matches the end marker")
    if bad := next((line for line in lines if NOT_PASSED.search(line)), None):
        fail(f"{path}: the run did not pass: {bad}")
    if void := next((line for line in lines if VOID.search(line)), None):
        fail(f"{path}: a stimulus did not happen as asked: {void}")
    sections = split_rows(lines)
    rows = [(name, body) for _, name, body in sections if name]
    for which, _ in proofs:
        if not any(which.search(name) for name, _ in rows):
            fail(f"{path}: no row matches the --proof for {which.pattern!r}")
    for name, body in rows:
        check_row(path, name, body, only, proofs)
    kept = [
        (f"[{label}] " if label else "") + normalize(line, masks)
        for label, _, body in sections
        for line in body
        if counts(line, only)
    ]
    if not kept and not rows:
        fail(f"{path}: no line matches --only")
    return kept, [name for name, _ in rows]


def compare(a: list[str], b: list[str], tolerance: int) -> list[str]:
    """Diff lines, with durations compared by value once the rest of a line matches."""
    texts = [[MS.sub("#", line) for line in side] for side in (a, b)]
    out = []
    matcher = difflib.SequenceMatcher(None, *texts, autojunk=False)
    for what, a1, a2, b1, b2 in matcher.get_opcodes():
        if what != "equal":
            out += [f"-{a1 + i + 1}: {line}" for i, line in enumerate(a[a1:a2])]
            out += [f"+{b1 + i + 1}: {line}" for i, line in enumerate(b[b1:b2])]
            continue
        for i, (x, y) in enumerate(zip(a[a1:a2], b[b1:b2], strict=True)):
            pairs = zip(MS.findall(x), MS.findall(y), strict=True)
            if any(abs(int(m) - int(n)) > tolerance for m, n in pairs):
                out += [f"-{a1 + i + 1}: {x}", f"+{b1 + i + 1}: {y}"]
    return out


def proof(text: str) -> tuple[re.Pattern, re.Pattern]:
    row, _, line = text.partition("=")
    if not row or not line:
        raise argparse.ArgumentTypeError(f"{text!r} is not ROW=REGEX")
    return re.compile(row), re.compile(line)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("a", type=Path)
    parser.add_argument("b", type=Path)
    parser.add_argument("--only", type=re.compile, default=re.compile(DEFAULT_ONLY))
    parser.add_argument("--end", type=re.compile, required=True)
    parser.add_argument("--mask", type=re.compile, action="append", default=[])
    parser.add_argument("--ms", type=int, default=50, metavar="N")
    parser.add_argument(
        "--proof", type=proof, action="append", default=[], metavar="ROW=REGEX"
    )
    args = parser.parse_args()
    (a, rows_a), (b, rows_b) = (
        read(path, args.only, args.end, args.mask, args.proof)
        for path in (args.a, args.b)
    )
    if rows_a != rows_b:
        fail(f"the captures do not hold the same rows: {rows_a} and {rows_b}")
    diff = compare(a, b, args.ms)
    for line in diff:
        print(line)
    unchecked = "" if rows_a else ", no rows found, rows not checked"
    print(
        f"{len(a)} and {len(b)} lines, {'different' if diff else 'the same'}{unchecked}"
    )
    sys.exit(1 if diff else 0)


if __name__ == "__main__":
    main()
