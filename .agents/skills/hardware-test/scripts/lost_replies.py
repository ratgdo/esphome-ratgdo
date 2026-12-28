"""Count the opener replies ratgdo lost after a reset, on the PR and on main.

  lost_replies.py --pr TIMELINE... --main TIMELINE...

A TIMELINE has `<seconds> A SERIAL <line>` for ratgdo's serial log and `<seconds> B <line>` for
templates/secplus2_fake_opener.yaml: secplus2_encoder.py's OUT, or a script's own. Call the fake's
`ratgdo_reset` action right before every reset, and let the serial log run on for 2 s after the last query. An
`A SERIAL capture ended` line ends the boot there; without it, whatever comes after the serial log is unclear.

Exit 0 when nothing was lost, 1 when a reply was, 2 when a timeline cannot tell. Both are printed when both
happen, and the 1 wins: a loss that was seen stays one.
"""

import argparse
from pathlib import Path
import re
import sys

from secplus2_encoder import NAMES, parse_packet

# the command that answers each is one higher
QUERIES = {0x080, 0x0A0, 0x307, 0x400, 0x409, 0x48B}
ROW = re.compile(r"\s*(\d+(?:\.\d+)?) (A SERIAL|B) (.*)")
RESET = re.compile(r"RATGDO RESET t=(\d+)")
CLOCK = re.compile(r"[RT]X rc=.* t=(\d+)")
HEARD = re.compile(r"RX rc=(\d+) id=\w+ (?:cmd=(\w+)|DOOR)")
REPLY = re.compile(r"TX rc=(\d+) cmd=(\w+) .* re=(\d+)")
# a packet is 22 ms on the wire, and the fake logs one it heard up to about 30 ms after its end
MEET_MS = 75
# a query this close to the next reset may not get its answer through
CUT_MS = 650
# ratgdo's log has to go on this long after a reply to show that it never came
TAIL_S = 2
# ratgdo first asks over 1 s after its boot line: a query up to this long after that line, which allows for late
# log lines, is from before the reboot
SYNC_S = 0.5


def score_boot(ratgdo: list[tuple], fake: list[tuple], end: float):
    """One boot, up to the fake's time `end`: (queries answered, lost replies, what it cannot judge)."""
    asked, received, garbled, last = {}, set(), set(), None
    for _, text in ratgdo:
        before, last = last, None
        # `received mine` is its own packet, echoed
        if "received mine" not in text and (packet := parse_packet(text)):
            rolling, cmd, _ = packet
            if "Encode" in text:
                asked[rolling] = cmd
            else:
                received.add(rolling)
                last = cmd
        elif (m := re.search(r"cmd=([0-9a-f]+) \(", text)) and before != int(m[1], 16):
            # not right after its `received` line, so that one was garbled
            garbled.add(int(m[1], 16))
    # only what the fake heard since the boot: ratgdo's codes can repeat after one
    heard, unsure, packets, replies, t = {}, set(), [], [], 0
    for at, text in fake:
        if at < ratgdo[0][0] + SYNC_S or not (m := CLOCK.search(text)):
            continue
        if int(m[1]) < t:
            return 0, [], ["the fake opener restarted, and its codes start over"]
        t = int(m[1])
        if m := HEARD.search(text):
            query, cmd = int(m[1]), int(m[2] or "280", 16)
            packets.append((cmd, t))
            if cmd in QUERIES:
                if query in heard:  # one may be a late line from before the boot
                    unsure.add(query)
                heard[query] = t
        elif m := REPLY.search(text):
            replies.append((int(m[1]), int(m[2], 16), t, int(m[3]), at))
            if int(m[3]) not in heard:  # the line of its query is missing
                unsure.add(int(m[3]))
    queries = {x for x, cmd in asked.items() if cmd in QUERIES} | unsure | heard.keys()
    queries = {x for x in queries if heard.get(x, 0) < end - CUT_MS}
    answered, lost = set(), []
    for rolling, cmd, t, query, seen in replies:
        if query not in queries - unsure or cmd != asked.get(query, 0) + 1:
            continue
        if rolling not in received:
            if ratgdo[-1][0] - seen < TAIL_S or cmd in garbled:
                continue
            met = [
                f"ratgdo's {NAMES.get(c, hex(c))} was heard {at - t} ms after it began"
                for c, at in packets
                if 0 <= at - t <= MEET_MS
            ]
            lost.append(
                f"{NAMES[cmd]} sent {t - heard[query]} ms after the opener heard {NAMES[cmd - 1]}; "
                + (met[0] if met else "no ratgdo packet near it")
            )
        answered.add(query)
    unclear = []
    if not answered or queries - answered:
        unclear = [
            f"judged {len(answered)} of {len(queries)} queries: no answer, or a gap in a log"
        ]
    return len(answered), lost, unclear


def score(path: Path):
    """score_boot() for every reset in the timeline; one it cannot judge does not stop the others."""
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except OSError as err:
        yield 0, [], [f"  {path}: {err.strerror}"]
        return
    rows = [(float(m[1]), m[2], m[3]) for line in lines if (m := ROW.match(line))]
    resets = [(i, int(m[1])) for i, x in enumerate(rows) if (m := RESET.search(x[2]))]
    marks = [(0, 0), *resets, (len(rows), float("inf"))]
    for n, ((start, _), (stop, end)) in enumerate(zip(marks, marks[1:], strict=False)):
        window = rows[start:stop]
        if ended := [i for i, x in enumerate(window) if x[2] == "capture ended"]:
            window = window[: ended[0] + 1]
        ratgdo, fake = (
            [(at, text) for at, tag, text in window if tag == side]
            for side in ("A SERIAL", "B")
        )
        boots = [i for i, (_, text) in enumerate(ratgdo) if "Log initialized" in text]
        if resets and not n and not boots:
            continue
        if n and len(boots) == 1:
            answered, lost, unclear = score_boot(ratgdo[boots[0] :], fake, end)
        else:
            why = f"{len(boots)} ratgdo boots after {min(n, 1)} RATGDO RESET lines"
            answered, lost, unclear = 0, [], [why]
        name = f"  {path} boot {n}: "
        yield answered, [name + x for x in lost], [name + x for x in unclear]


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--pr", type=Path, nargs="+", required=True)
    parser.add_argument("--main", type=Path, nargs="+", required=True)
    args = parser.parse_args()
    any_lost = any_unclear = False
    for name, paths in (("PR", args.pr), ("main", args.main)):
        boots = [boot for path in paths for boot in score(path)]
        lost, unclear = ([x for boot in boots for x in boot[i]] for i in (1, 2))
        answered = [boot[0] for boot in boots if boot[0]]
        head = f"{len(lost)} of {sum(answered)} answers lost, in {len(answered)} boots"
        print(f"{name}: {head}", *lost, sep="\n")
        if unclear:
            print("  cannot judge:", *unclear, sep="\n")
        any_lost |= bool(lost)
        any_unclear |= bool(unclear)
    sys.exit(1 if any_lost else 2 if any_unclear else 0)


if __name__ == "__main__":
    main()
