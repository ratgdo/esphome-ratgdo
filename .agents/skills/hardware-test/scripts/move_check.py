"""Does the shown position follow the door during each move, not only at its end.

  move_check.py LOG... [--moves N]

An end report puts the position right, so a build that counts the wrong way still ends every move at 0 or 1.
Reads the cover positions in a timeline of drive.py or secplus2_encoder.py, or in a capture with the CPOS lines of
drycontact_opener_fake.yaml. Only the last run in a file counts, from the
last `RUN START`, or the last `===== START` when there is more than one. A move is BAD when its position runs back by more
than 0.05 in all (0.15 when the door is turned), when it covers 0.2 or more and shows nothing between its ends, or
when it stays at its start although the encoder's count, or the time against the known duration, says 0.2 or more.
Any other move under 0.2 is too short to judge.

A jump is right, and the move not judged, when the log says so: the encoder's ends or the duration were not
learned yet, the fake encoder ran in one burst, or the door moved without an encoder step. After that the count is off until the next calibration, so
later jumps are not judged either. A log that starts after the boot lacks "no saved calibration"; then only the
line that learns the end or the duration tells.

Exit 1 when a move is BAD, else 2 when a log has fewer than --moves (1) judged moves, else 0.
"""

import argparse
from pathlib import Path
import re
import sys

from capture_diff import ROWS_START, last_run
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
STEP = re.compile(
    r"(?:Encoder: step=|STATE encoder=)(-?[\d.]+)(?: min=(-?\d+) max=(-?\d+))?"
)
# The host's clock in front of a line, or the device's behind the tag
CLOCK = re.compile(r"^\s*\[?(\d\d):(\d\d):(\d\d\.\d+)")
SECONDS = re.compile(r"^(\d{9,}\.\d+)\s")
MILLIS = re.compile(r"\]: \[(\d+)\] ")
# A travel of the fake encoder takes 0.2 s, too short to show a position
BURST = re.compile(r"\bSENT (?:fwd|back)h?\b|'Enc (?:fwd|back)[^']*' Pressed")
UNLEARNED = re.compile(r"no saved calibration|calibration and step counter cleared")
LOADED = re.compile(r"Encoder: loaded cal .*min_cal=(\d+) max_cal=(\d+)")
LEARNED_END = re.compile(r"Encoder: initial (upper|lower)")
DURATION = re.compile(
    r"(?:Set |STATE )(opening|closing)[ _]duration(?:: |=)([\d.]+)", re.IGNORECASE
)


def when(line: str) -> float | None:
    """The line's time in seconds, when it has one."""
    if m := SECONDS.search(line):
        return float(m[1])
    if m := CLOCK.search(line):
        return int(m[1]) * 3600 + int(m[2]) * 60 + float(m[3])
    m = MILLIS.search(line)
    return int(m[1]) / 1000 if m else None


def door_travel(move: dict) -> float:
    """How far the door went by the encoder's count or, without one, by the time; 0 when the log does not say."""
    if move["steps"] is not None:
        span = move["range"]
        return (
            (max(move["steps"]) - min(move["steps"])) / span
            if span and move["steps"]
            else 0
        )
    if None in (move["from"], move["to"]) or not move["duration"]:
        return 0
    took = move["to"] - move["from"]
    took += 86400 if took < 0 else 0  # past midnight
    return took / move["duration"] if took >= 1 else 0


def judge(move: dict) -> dict:
    """The move's name and travel, and what is wrong with it; "" when nothing is."""
    shown = move["shown"]
    # A jump can come with the operation, so the positions at rest count
    path = [p for p in (move["before"], *shown, move["after"]) if p is not None]
    start, end = path[0], path[-1]
    steps = [(b - a) * move["dir"] for a, b in zip(path, path[1:], strict=False)]
    back = -sum(s for s in steps if s < 0)
    travel = abs(end - start)
    between = any(min(abs(p - start), abs(p - end)) > BACK_MAX for p in shown)
    extent = max(path) - min(path)
    room = 1 - start if move["dir"] > 0 else start
    stuck = extent <= BACK_MAX + EPS and min(room, door_travel(move)) > TRAVEL_MIN - EPS
    bad = skipped = ""
    if back > (TURN_BACK_MAX if move["turned"] else BACK_MAX) + EPS:
        bad = f"the position ran back by {back:.2f} during the move"
    elif stuck or (travel > TRAVEL_MIN - EPS and not between):
        if {"upper", "lower", "opening" if move["dir"] > 0 else "closing"} & move[
            "unlearned"
        ]:
            skipped = "nothing learned yet"
        elif move["burst"]:
            skipped = "the encoder ran in one burst"
        elif move["steps"] == []:
            skipped = "no encoder step"
        elif move["lost"]:
            skipped = "the door moved without encoder steps before, so the count is off"
        else:
            bad = "the position did not follow the move"
    elif extent < TRAVEL_MIN - EPS:
        skipped = "too short to judge"
    return {
        "name": f"{'opening' if move['dir'] > 0 else 'closing'} {start:.2f} -> {end:.2f}",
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
    started = False
    counted_from = 0  # the first move of the present calibration
    learner: dict | None = None  # the move that a learned end or duration comes from
    rest: float | None = None  # the position at rest
    # Steps before the opener's report belong to the move that it starts
    early: list[float] = []
    span = 0
    count: float | None = None
    durations: dict[str, float] = {}
    for line in lines if form else ():
        starts, cleared = ROWS_START.search(line), UNLEARNED.search(line)
        if starts and not started:
            started = True
        elif starts or cleared or BOOT.search(line):
            # A new segment; a calibration reset leaves a move under way going
            moving = moving and bool(cleared)
            if not moving:
                learner = rest = None
            early, count, burst = [], None, False
            if starts:
                # What the boot before it logged about the ends and durations stays
                moves, counted_from = [], 0
            if cleared:
                unlearned |= {"upper", "lower"}
                lost, counted_from = False, len(moves)
        elif m := form.search(line):
            position, direction = float(m[1]), DIRECTION.get(m[2], 0)
            if moving and moves[-1]["dir"] != direction:
                moves[-1].update(turned=direction != 0, to=when(line))
                if not direction:
                    moves[-1]["after"] = position
                moving, rest = False, None
            if direction and not moving:
                lost = lost or (
                    len(moves) > counted_from
                    and judge(moves[-1])["skipped"] == "no encoder step"
                )
                moves.append(
                    {
                        "dir": direction,
                        # At rest before and after the move; None at a turn, where the door does not rest
                        "before": rest,
                        "shown": [],
                        "after": None,
                        "turned": False,
                        "steps": early if encoder else None,
                        "range": span,
                        "duration": durations.get(
                            "opening" if direction > 0 else "closing"
                        ),
                        "from": when(line),
                        "to": None,
                        "unlearned": set(unlearned),
                        "lost": lost,
                        "burst": burst,
                    }
                )
                learner = moves[-1]
                burst, early = False, []
                moving = True
            if moving:
                moves[-1]["shown"].append(position)
            else:
                rest = position
        elif BURST.search(line):
            # A dry contact door only shows its move once the encoder runs
            if moving:
                moves[-1]["burst"] = True
            else:
                burst = True
        elif m := STEP.search(line):
            if m[2]:
                span = int(m[3]) - int(m[2])
            if moving:
                moves[-1]["range"] = moves[-1]["range"] or span
            # The first state a client gets is no step, nor is the line of a sync
            if "dist_closed=" not in line and (
                "Encoder: " in m[0] or count not in (None, float(m[1]))
            ):
                steps = moves[-1]["steps"] if moving else early
                if not steps and count is not None:
                    steps.append(count)  # the count at rest: lines can be missing
                steps.append(float(m[1]))
            count = float(m[1])
        elif m := LOADED.search(line):
            # At a boot; bit 0 of each flag says that the end is learned
            for end, flag in (("lower", m[1]), ("upper", m[2])):
                (unlearned.discard if int(flag) & 1 else unlearned.add)(end)
        elif "Encoder stopped" in line:
            early, burst = [], False  # they were of the move that ended
        elif m := LEARNED_END.search(line) if encoder else DURATION.search(line):
            what = m[1].lower()
            known = what in durations
            if not encoder and float(m[2]) == 0:
                unlearned.add(what)
                durations.pop(what, None)
                learner = learner if moving else None
                continue
            unlearned.discard(what)
            if not encoder:
                durations[what] = float(m[2])
            # It was not known: the move that ended here had to do without it
            if learner and not known:
                learner["unlearned"].add(what)
    if moving:
        times = (t for x in reversed(lines) if (t := when(x)) is not None)
        moves[-1]["to"] = next(times, None)
    return [judge(m) for m in moves]


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("logs", nargs="+", type=Path, metavar="LOG")
    parser.add_argument("--moves", type=int, default=1, metavar="N")
    args = parser.parse_args()
    bad = incomplete = False
    for path in args.logs:
        try:
            found = read(
                path.read_text(encoding="utf-8", errors="replace").splitlines()
            )
        except OSError as err:
            fail(f"{path}: {err.strerror}")
        for v in found:
            what = f"BAD, {v['bad']}" if v["bad"] else "ok"
            if v["skipped"]:
                what = f"not judged, {v['skipped']}"
            print(f"{path}: {v['name']}: {what}")
        judged = [v for v in found if not v["skipped"]]
        print(f"{path}: {len(judged)} judged, {len(found) - len(judged)} not judged")
        bad = bad or any(v["bad"] for v in judged)
        if len(judged) < max(args.moves, 1):
            print(f"{path}: INCOMPLETE, fewer than {max(args.moves, 1)} judged moves")
            incomplete = True
    sys.exit(1 if bad else 2 if incomplete else 0)


if __name__ == "__main__":
    main()
