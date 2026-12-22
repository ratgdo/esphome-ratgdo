"""Diff what two serial captures or timelines say, without their clocks.

  capture_diff.py A B [--only REGEX] [--end REGEX] [--mask REGEX ...] [--ms N]

Takes the lines --only matches and drops what differs between any two runs: colours, the capture's and the
scripts' timestamps, the source line number of the tag and the device's own `[millis]` at the start of a
message. Wi-Fi, safe_mode and slow-loop warnings are left out. Durations ("497 ms") count as equal within
--ms (50) of each other. --mask blanks more, such as an estimated position (`--mask 'pos=[0-9.]+'`). --end
names the line that a finished run logs last; a capture without it was cut off, so what it does not show
proves nothing.

Exit 0 when the lines are the same, 1 when they differ, 2 when a capture is unreadable, empty or cut off.
"""

import argparse
import difflib
from pathlib import Path
import re
import sys

DEFAULT_ONLY = (
    r"Door state|Door action|Door never left|boundary|calibrat|loaded cal|Encoder stopped|Obstruction|"
    r"SNAP|PRESS|\[[WE]\]\["
)
NOISE = re.compile(r"\[wifi|\[safe_mode|\]: wifi |took a long time")
MS = re.compile(r"\b(\d+)(?= ms\b)")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
STAMP = re.compile(r"^\s*\[?\d\d:\d\d:\d\d(?:\.\d+)?\]?\s*")
LINE_NUMBER = re.compile(r"(\[[A-Z]\]\[[\w.\-]+):\d+\]")
MILLIS = re.compile(r"(\[[A-Z]\]\[[\w.\-]+\]:\s*)\[\d+\]\s*")


def normalize(line: str, masks: list[re.Pattern]) -> str:
    line = STAMP.sub("", ANSI.sub("", line))
    line = MILLIS.sub(r"\1", LINE_NUMBER.sub(r"\1]", line))
    for mask in masks:
        line = mask.sub("#", line)
    return line.rstrip()


def read(path: Path, only: re.Pattern, end: re.Pattern | None, masks) -> list[str]:
    """The capture's normalized lines; exits 2 when it cannot prove anything."""
    try:
        text = path.read_text(errors="replace")
    except OSError as err:
        print(f"{path}: {err.strerror}", file=sys.stderr)
        sys.exit(2)
    lines = text.splitlines()
    if end and not any(end.search(line) for line in lines):
        print(f"{path}: cut off, no line matches the end marker", file=sys.stderr)
        sys.exit(2)
    kept = [
        normalize(line, masks)
        for line in lines
        if only.search(line) and not NOISE.search(line)
    ]
    if not kept:
        print(f"{path}: no line matches --only", file=sys.stderr)
        sys.exit(2)
    return kept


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


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("a", type=Path)
    parser.add_argument("b", type=Path)
    parser.add_argument("--only", type=re.compile, default=re.compile(DEFAULT_ONLY))
    parser.add_argument("--end", type=re.compile)
    parser.add_argument("--mask", type=re.compile, action="append", default=[])
    parser.add_argument("--ms", type=int, default=50, metavar="N")
    args = parser.parse_args()
    a, b = (read(path, args.only, args.end, args.mask) for path in (args.a, args.b))
    diff = compare(a, b, args.ms)
    print(
        "\n".join(
            [
                *diff,
                f"{len(a)} and {len(b)} lines, {'different' if diff else 'the same'}",
            ]
        )
    )
    if not args.end:
        print("NOTE no --end marker given: a capture that was cut off looks complete")
    sys.exit(1 if diff else 0)


if __name__ == "__main__":
    main()
