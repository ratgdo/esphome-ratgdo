"""Diff what two serial captures or timelines say, without their clocks.

  capture_diff.py A B --end REGEX [--only REGEX] [--mask REGEX ...] [--ms N] [--row REGEX]
                  [--proof ROW=REGEX ...]

Takes the lines --only matches and drops what differs between any two runs: colours, the capture's and the
scripts' timestamps, the source line number of the tag and the device's own `[millis]` at the start of a
message. Wi-Fi, safe_mode and slow-loop warnings are left out. Durations ("497 ms") count as equal within
--ms (50) of each other. --mask blanks more, such as an estimated position (`--mask 'pos=[0-9.]+'`). --end
names the line that a finished run logs last; a capture without it was cut off, so what it does not show
proves nothing. The drivers append their timelines: only the last run in a file counts, and one that
ended with END FAIL or END incomplete is refused.

Two rows whose stimulus never acted say the same: nothing. --row (`===== `, as fk::mark() writes) names the lines
that start a row, and the text behind the match is the row's name. Both captures must have the same rows, and a row with
no --only line is void unless --proof shows its stimulus: `--proof 'beam=BEAM .*blocked'` wants a line that matches
`BEAM .*blocked` in every row whose name matches `beam`. Name one for each stimulus the rows send.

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
NOT_PASSED = re.compile(r"\bEND (?:FAIL|incomplete)\b")
# Marks around the rows, not rows of their own
NOT_A_ROW = re.compile(r"(?:START|END|DONE)\b")
RUN_START = re.compile(r"\bRUN START$")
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


def check_rows(path: Path, lines: list[str], only, row, proofs) -> list[str]:
    """The names of the capture's rows; exits 2 when a row shows no sign of its stimulus."""
    rows: list[tuple[str, list[str]]] = []
    current = None
    for line in lines:
        if m := row.search(line):
            name = ANSI.sub("", line[m.end() :]).strip()
            current = None if NOT_A_ROW.match(name) else []
            if current is not None:
                rows.append((name, current))
        elif current is not None:
            current.append(line)
    for which, _ in proofs:
        if not any(which.search(name) for name, _ in rows):
            fail(f"{path}: no row matches the --proof for {which.pattern!r}")
    for name, body in rows:
        wanted = [proof for which, proof in proofs if which.search(name)]
        for proof in wanted:
            if not any(proof.search(line) for line in body):
                fail(f"{path}: row {name!r} is void, no line matches {proof.pattern!r}")
        if not wanted and not any(
            only.search(line) and not NOISE.search(line) for line in body
        ):
            fail(f"{path}: row {name!r} is void, it is empty and has no --proof")
    return [name for name, _ in rows]


def read(
    path: Path, only: re.Pattern, end: re.Pattern, masks, *, row, proofs
) -> tuple[list[str], list[str]]:
    """The capture's normalized lines and its rows; exits 2 when it cannot prove anything."""
    try:
        text = path.read_text(errors="replace")
    except OSError as err:
        fail(f"{path}: {err.strerror}")
    lines = text.splitlines()
    start = max(
        (i for i, line in enumerate(lines) if RUN_START.search(line)), default=0
    )
    lines = lines[start:]
    if not any(end.search(line) for line in lines):
        fail(f"{path}: cut off, no line matches the end marker")
    if bad := next((line for line in lines if NOT_PASSED.search(line)), None):
        fail(f"{path}: the run did not pass: {bad}")
    kept = [
        normalize(line, masks)
        for line in lines
        if only.search(line) and not NOISE.search(line)
    ]
    if not kept:
        fail(f"{path}: no line matches --only")
    return kept, check_rows(path, lines, only, row, proofs)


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
    parser.add_argument("--row", type=re.compile, default=re.compile("===== "))
    parser.add_argument(
        "--proof", type=proof, action="append", default=[], metavar="ROW=REGEX"
    )
    args = parser.parse_args()
    (a, rows_a), (b, rows_b) = (
        read(path, args.only, args.end, args.mask, row=args.row, proofs=args.proof)
        for path in (args.a, args.b)
    )
    if rows_a != rows_b:
        fail(f"the captures do not hold the same rows: {rows_a} and {rows_b}")
    diff = compare(a, b, args.ms)
    for line in diff:
        print(line)
    print(f"{len(a)} and {len(b)} lines, {'different' if diff else 'the same'}")
    sys.exit(1 if diff else 0)


if __name__ == "__main__":
    main()
