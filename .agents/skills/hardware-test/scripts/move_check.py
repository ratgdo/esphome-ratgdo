"""Does the shown position follow the door during each move, not only at its end.

  move_check.py LOG... [--moves N]

An end report puts the position right, so a build that counts the wrong way still ends every move at 0 or 1.
Reads the cover positions in a timeline of drive.py or secplus2_encoder.py, or in a capture with the CPOS lines of
drycontact_opener_fake.yaml. Only the last run in a file counts. A move is BAD when its position runs back by more
than 0.05 in all (0.15 when the door is turned), or when it covers 0.2 or more and shows nothing between its ends.

Such a jump is right, and the move not judged, when the log says so: the encoder's ends or the duration were not
learned yet, the fake encoder ran in one burst, or the door moved without an encoder step. After that the count is off until the next calibration, so
later jumps are not judged either. A log that starts after the boot lacks "no saved calibration"; then only the
line that learns the end or the duration tells.

Exit 0 when every judged move is right, 1 when one is BAD, 2 when a log has fewer than --moves (1) judged moves
that cover 0.2.
"""

import argparse
from pathlib import Path
import re
import sys

from capture_diff import last_run
from compare_code import fail

BACK_MAX = 0.05  # one step back, or a corrected estimate
TURN_BACK_MAX = 0.15  # a turned door runs a few steps back before the operation says so
TRAVEL_MIN = 0.2  # a shorter move does not show whether the position follows
EPS = 1e-6  # the timelines print two or three decimals
DIRECTION = {"IS_OPENING": 1, "IS_CLOSING": -1, "1": 1, "2": -1}
# One log can hold the same positions twice, some of them late: the first form that occurs is read
FORMS = (
    re.compile(r"\bSTATE door=\(([\d.]+), '(\w+)'\)"),
    re.compile(r"\bpos=([\d.]+) op=(I\w+)"),
    re.compile(r"\bCPOS ratgdo=([\d.]+) op=(\d)"),
)
BOOT = re.compile(r"\brst:0x|Rebooting safely|setup\(\) finished")
STEP = re.compile(r"Encoder: step=|STATE encoder=")
# A travel of the fake encoder takes 0.2 s, too short to show a position
BURST = re.compile(r"\bSENT (?:fwd|back)h?\b|'Enc (?:fwd|back)[^']*' Pressed")
UNLEARNED = re.compile(r"no saved calibration|calibration and step counter cleared")
LEARNED_END = re.compile(r"Encoder: initial (upper|lower)")
DURATION = re.compile(
    r"(?:Set |STATE )(opening|closing)[ _]duration(?:: |=)([\d.]+)", re.IGNORECASE
)


def judge(move: dict) -> dict:
    """The move's name and travel, and what is wrong with it; "" when nothing is."""
    shown, turned = move["shown"], move["turned"]
    start, end = shown[0], shown[-1] if move["end"] is None else move["end"]
    steps = [(b - a) * move["dir"] for a, b in zip(shown, shown[1:], strict=False)]
    back = -sum(s for s in steps if s < 0)
    travel = abs(end - start)
    between = any(min(abs(p - start), abs(p - end)) > BACK_MAX for p in shown)
    bad = skipped = ""
    if back > (TURN_BACK_MAX if turned else BACK_MAX) + EPS:
        bad = f"the position ran back by {back:.2f} during the move"
    elif travel > TRAVEL_MIN - EPS and not between:
        if {"upper", "lower", "opening" if move["dir"] > 0 else "closing"} & move[
            "unlearned"
        ]:
            skipped = "nothing learned yet"
        elif move["burst"]:
            skipped = "the encoder ran in one burst"
        elif move["steps"] == 0:
            skipped = "no encoder step"
        elif move["lost"]:
            skipped = "the door moved without encoder steps before, so the count is off"
        else:
            bad = "the position did not follow the move"
    return {
        "name": f"{'opening' if move['dir'] > 0 else 'closing'} {start:.2f} -> {end:.2f}",
        "travel": max(travel, max(shown) - min(shown)),
        "bad": bad,
        "skipped": skipped,
    }


def read(lines: list[str]) -> list[dict]:
    """The judged moves of the last run in these lines."""
    lines = last_run(lines)
    form = next((f for f in FORMS if any(f.search(x) for x in lines)), None)
    encoder = any(STEP.search(x) for x in lines)
    moves: list[dict] = []
    moving = False
    unlearned: set[str] = set()
    lost = burst = False
    for line in lines if form else ():
        if m := form.search(line):
            position, direction = float(m[1]), DIRECTION.get(m[2], 0)
            if moving and moves[-1]["dir"] != direction:
                moves[-1].update(end=position, turned=direction != 0)
                moving = False
            if direction and not moving:
                lost = (
                    lost
                    or bool(moves)
                    and judge(moves[-1])["skipped"] == ("no encoder step")
                )
                # From its own first position: the last of the move before it can come with the new operation
                moves.append(
                    {
                        "dir": direction,
                        "shown": [],
                        "end": None,
                        "turned": False,
                        "steps": 0 if encoder else None,
                        "unlearned": set(unlearned),
                        "lost": lost,
                        "burst": burst,
                    }
                )
                burst = False
                moving = True
            if moving:
                moves[-1]["shown"].append(position)
        elif BOOT.search(line):
            moving = False  # the position after a boot is not its end
        elif BURST.search(line):
            # A dry contact door only shows its move once the encoder runs
            if moving:
                moves[-1]["burst"] = True
            else:
                burst = True
        elif STEP.search(line):
            if moves:
                moves[-1]["steps"] += 1
        elif UNLEARNED.search(line):
            unlearned |= {"upper", "lower"}
            lost = False
        elif m := LEARNED_END.search(line) if encoder else DURATION.search(line):
            what = m[1].lower()
            if not encoder and float(m[2]) == 0:
                unlearned.add(what)
                continue
            unlearned.discard(what)
            # Logged once, when it was not known: the move that ended here had to do without it
            if moves:
                moves[-1]["unlearned"].add(what)
    return [judge(m) for m in moves]


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("logs", nargs="+", type=Path, metavar="LOG")
    parser.add_argument("--moves", type=int, default=1, metavar="N")
    args = parser.parse_args()
    code = 0
    for path in args.logs:
        try:
            found = read(path.read_text(errors="replace").splitlines())
        except OSError as err:
            fail(f"{path}: {err.strerror}")
        for v in found:
            what = f"BAD, {v['bad']}" if v["bad"] else "ok"
            if v["skipped"]:
                what = f"not judged, {v['skipped']}"
            print(f"{path}: {v['name']}: {what}")
        judged = [v for v in found if not v["skipped"]]
        print(f"{path}: {len(judged)} judged, {len(found) - len(judged)} not judged")
        if any(v["bad"] for v in judged):
            code = max(code, 1)
        long = sum(v["travel"] > TRAVEL_MIN - EPS for v in judged)
        if long < max(args.moves, 1):
            print(f"{path}: INCOMPLETE, {long} judged moves of {TRAVEL_MIN} or more")
            code = 2
    sys.exit(code)


if __name__ == "__main__":
    main()
