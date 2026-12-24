"""Count the opener replies ratgdo lost after a reset, on the PR and on main.

  lost_replies.py --pr TIMELINE... --main TIMELINE...

A TIMELINE has `<time> A <line>` for ratgdo, its boot over serial included, and `<time> B <line>` for
templates/secplus2_fake_opener.yaml: secplus2_encoder.py's OUT, or a script's own. Call the fake's
`ratgdo_reset` action right before every reset, and let the log run on for 2 s after the last query.

Exit 0 when nothing was lost, 1 when a reply was, 2 when a timeline cannot tell.
"""

import argparse
from collections import Counter
from pathlib import Path
import re
import sys

from compare_code import fail
from secplus2_encoder import NAMES, parse_packet

# the command that answers each is one higher
QUERIES = {0x080, 0x0A0, 0x307, 0x400, 0x409, 0x48B}
RESET = re.compile(r"RATGDO RESET t=(\d+)")
HEARD = re.compile(r"RX rc=(\d+) id=\w+ (?:cmd=(\w+)|DOOR).* t=(\d+)")
REPLY = re.compile(r"TX rc=(\d+) cmd=(\w+) .* t=(\d+) re=(\d+)")
# a packet is 22 ms on the wire, and the fake logs one it heard up to about 30 ms after its end
MEET_MS = 75
# a query this close to the next reset may not get its answer through
CUT_MS = 650


def score_boot(ratgdo: list[str], fake: list[str], end: float):
    """One boot, up to the fake's time `end`: (queries answered, lost replies, queries it cannot judge)."""
    asked, received, garbled = {}, set(), Counter()
    for text in ratgdo:
        if packet := parse_packet(text):
            rolling, cmd, _ = packet
            if "Encode" in text:
                asked[rolling] = cmd
            else:
                received.add(rolling)
                garbled[cmd] -= 1
        elif m := re.search(r"cmd=([0-9a-f]+) \(", text):
            garbled[int(m[1], 16)] += 1  # above 0: its `received` line was garbled
    # only what the fake heard since the reset: ratgdo's codes can repeat after one
    heard, packets, replies = {}, [], []
    for text in fake:
        if m := HEARD.search(text):
            cmd, t = int(m[2] or "280", 16), int(m[3])
            packets.append((cmd, t))
            if cmd in QUERIES:
                heard[int(m[1])] = t
        elif (m := REPLY.search(text)) and int(m[4]) in heard:
            replies.append((int(m[1]), int(m[2], 16), int(m[3]), int(m[4])))
    queries = {rolling for rolling, cmd in asked.items() if cmd in QUERIES}
    queries = {x for x in queries | heard.keys() if heard.get(x, 0) < end - CUT_MS}
    answered, lost = set(), []
    for rolling, cmd, t, query in replies:
        if query not in queries or cmd != asked.get(query, 0) + 1:
            continue
        if rolling not in received:
            if garbled[cmd] > 0:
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
    return len(answered), lost, len(queries - answered)


def score(path: Path):
    """score_boot() for every reset in the timeline."""
    try:
        lines = path.read_text(errors="replace").splitlines()
    except OSError as err:
        fail(f"{path}: {err.strerror}")
    rows = [row for line in lines if len(row := line.split(maxsplit=2)) == 3]
    resets = [(i, int(m[1])) for i, x in enumerate(rows) if (m := RESET.search(x[2]))]
    if not resets:
        fail(f"{path}: no RATGDO RESET line from the fake opener")
    resets.append((len(rows), float("inf")))
    for (start, _), (stop, end) in zip(resets, resets[1:], strict=False):
        ratgdo, fake = (
            [text for _, tag, text in rows[start:stop] if tag == side] for side in "AB"
        )
        boots = [i for i, text in enumerate(ratgdo) if "Log initialized" in text]
        if len(boots) != 1:
            fail(f"{path}: {len(boots)} ratgdo boots in the log after one reset")
        yield score_boot(ratgdo[boots[0] :], fake, end)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--pr", type=Path, nargs="+", required=True)
    parser.add_argument("--main", type=Path, nargs="+", required=True)
    args = parser.parse_args()
    code = 0
    for name, paths in (("PR", args.pr), ("main", args.main)):
        boots = [boot for path in paths for boot in score(path)]
        lost = [f"boot {n}: {x}" for n, boot in enumerate(boots, 1) for x in boot[1]]
        answered, unclear = (sum(boot[i] for boot in boots) for i in (0, 2))
        print(f"{name}: {len(lost)} of {answered} answers lost, in {len(boots)} boots")
        for text in lost:
            print(f"  {text}")
        if unclear or not answered:
            print(
                f"  {unclear} queries with no answer, or a gap in a log: look by hand"
            )
            code = code or 2
        if lost:
            code = 1
    sys.exit(code)


if __name__ == "__main__":
    main()
