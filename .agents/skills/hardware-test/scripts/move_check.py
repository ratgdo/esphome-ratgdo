"""Does the shown position follow the door during each move, not only at its end.

  move_check.py LOG... [--moves N] [--last N]

An end report puts the position right, so a build that counts the wrong way still ends every move at 0 or 1.
Reads the cover positions in a timeline of drive.py or secplus2_encoder.py, or in a capture with the CPOS lines of
drycontact_opener_fake.yaml or `COVER position=0.52 op=1` lines (op 1 opening, 2 closing). Only the last run in a file
counts. A move is BAD when its position runs back by more than 0.05 in all (0.15 when the door is turned), or when it
covers 0.2 or more and less than a quarter of that came in steps under 0.2 (it jumped at the end). The first moves of an uncalibrated
encoder, and moves without learned durations, do jump: leave them out with --last.

Exit 0 when every move is right, 1 when one is BAD, 2 when a log has fewer than --moves (1) moves that cover 0.2.
"""

import argparse
from pathlib import Path
import re
import sys

BACK_MAX = 0.05  # one step back, or a corrected estimate
TURN_BACK_MAX = 0.15  # a turned door runs a few steps back before the operation says so
TRAVEL_MIN = 0.2  # a shorter move does not show whether the position follows
JUMP = 0.2
DIRECTION = {"IS_OPENING": 1, "IS_CLOSING": -1, "1": 1, "2": -1}
# One log can hold the same positions twice, some of them late: the first form that occurs is read
FORMS = (
    re.compile(r"\b(?:STATE|START) door=\(([\d.]+), '(\w+)'\)"),
    re.compile(r"\bpos=([\d.]+) op=(I\w+)"),
    re.compile(r"\bCPOS ratgdo=([\d.]+) op=(\d)"),
    re.compile(r"\bCOVER position=([\d.]+) op=(\d)"),
)
RUN_START = re.compile(r"\bRUN START$")
BOOT = re.compile(r"\brst:0x|Rebooting safely|setup\(\) finished")


class Moves:
    """Splits the positions a cover shows into moves."""

    def __init__(self) -> None:
        self.done: list[dict] = []
        self.move: dict | None = None

    def feed(self, position: float, operation: str) -> None:
        direction = DIRECTION.get(operation, 0)
        if self.move and self.move["dir"] != direction:
            self.move["end"] = position
            self.move["turned"] = direction != 0
            self.finish()
        if direction and self.move is None:
            # From its own first position: the last of the move before it can come with the new operation
            self.move = {"dir": direction, "shown": [], "end": None, "turned": False}
        if self.move:
            self.move["shown"].append(position)

    def finish(self) -> None:
        if self.move:
            self.done.append(self.move)
        self.move = None


def judge(move: dict) -> dict:
    shown = move["shown"]
    steps = [(b - a) * move["dir"] for a, b in zip(shown, shown[1:], strict=False)]
    end = shown[-1] if move["end"] is None else move["end"]
    travel = abs(end - shown[0])
    back = -sum(s for s in steps if s < 0)
    followed = sum(s for s in steps if 0 < s < JUMP)
    allowed = TURN_BACK_MAX if move["turned"] else BACK_MAX
    # Tolerances of a rounding error: the timelines print two or three decimals
    return {
        "name": f"{'opening' if move['dir'] > 0 else 'closing'} {shown[0]:.2f} -> {end:.2f}",
        "travel": max(travel, max(shown) - min(shown)),
        "back": round(back, 3) if back > allowed + 1e-6 else 0,
        "jumped": travel > TRAVEL_MIN - 1e-6 and followed < travel / 4,
    }


def why(verdict: dict) -> str:
    """What is wrong with a judged move; empty when nothing is."""
    if verdict["back"]:
        return f"the position ran back by {verdict['back']:.2f} during the move"
    if verdict["jumped"]:
        return "the position did not follow the move"
    return ""


def read(lines: list[str]) -> list[dict]:
    """The judged moves of the last run in these lines."""
    start = max((i for i, x in enumerate(lines) if RUN_START.search(x)), default=0)
    lines = lines[start:]
    form = next((f for f in FORMS if any(f.search(x) for x in lines)), None)
    moves = Moves()
    for line in lines if form else ():
        if m := form.search(line):
            moves.feed(float(m[1]), m[2])
        elif BOOT.search(line):
            moves.finish()  # the position after a boot is not its end
    moves.finish()
    return [judge(m) for m in moves.done]


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("logs", nargs="+", type=Path, metavar="LOG")
    parser.add_argument("--moves", type=int, default=1, metavar="N")
    parser.add_argument(
        "--last", type=int, default=0, metavar="N", help="judge only the last N moves"
    )
    args = parser.parse_args()
    code = 0
    for path in args.logs:
        try:
            found = read(path.read_text(errors="replace").splitlines())
        except OSError as err:
            print(f"{path}: {err.strerror}", file=sys.stderr)
            sys.exit(2)
        found = found[-args.last :]  # 0: all
        for verdict in found:
            bad = why(verdict)
            print(f"{path}: {verdict['name']}: {'BAD, ' + bad if bad else 'ok'}")
            code = max(code, 1 if bad else 0)
        long = sum(v["travel"] > TRAVEL_MIN - 1e-6 for v in found)
        if long < max(args.moves, 1):
            print(f"{path}: INCOMPLETE, {long} moves of {TRAVEL_MIN} or more")
            code = 2
    sys.exit(code)


if __name__ == "__main__":
    main()
