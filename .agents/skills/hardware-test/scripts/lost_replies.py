"""Count the opener replies ratgdo lost after a reset, on the PR and on main.

  lost_replies.py --pr TIMELINE... --main TIMELINE...

A TIMELINE holds the lines of ratgdo and of templates/secplus2_fake_opener.yaml in one file, as
`<time> <A or B> [LOG|SERIAL] <line>`: secplus2_encoder.py's OUT, or a script's own. Call the fake's
`ratgdo_reset` action right before every reset; each boot runs from that line to the next one. A reply is
lost when ratgdo sent its query in that boot and never decoded the answer. Replies to queries from before the
boot do not count. Let the log run on for 2 s after the last query.

Exit 0 when nothing was lost, 1 when a reply or a query was, 2 when a timeline cannot tell.
"""

import argparse
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
import re
import sys

from compare_code import fail
from secplus2_encoder import NAMES

# query: the reply that answers it
REPLIES = {
    0x080: 0x081,
    0x0A0: 0x0A1,
    0x307: 0x308,
    0x400: 0x401,
    0x409: 0x40A,
    0x48B: 0x48C,
}
LINE = re.compile(r"^\s*\S+ (\w) (?:(LOG|SERIAL|API|ST|MARK) )?(.*)")
RESET = re.compile(r"RATGDO RESET t=(\d+)")
ENCODE = re.compile(r"Encode rolling=([0-9a-f]+) fixed=([0-9a-f]+) data=([0-9a-f]+)")
RECEIVED = re.compile(r"received rolling=([0-9a-f]+)")
DECODED = re.compile(
    r"cmd=([0-9a-f]+) \(\w+\) byte2=([0-9a-f]+) byte1=([0-9a-f]+) nibble=([0-9a-f]+)"
)
HEARD = re.compile(r"RX rc=(\d+) id=[0-9a-f]+ (?:cmd=([0-9a-f]+)|DOOR).*? t=(\d+)")
SENT = re.compile(
    r"TX rc=(\d+) cmd=([0-9a-f]+) nib=(\d+) b1=([0-9a-f]+) b2=([0-9a-f]+) t=(\d+)(?: re=(\d+))?"
)
# a packet is 22 ms on the wire, and the fake logs one it heard up to about 30 ms after its end
MEET_MS = 75
# ratgdo logs a packet up to about this long after it began
DECODE_MS = 150
# the fake answers a query within this time
REPLY_MS = 500


@dataclass
class Tally:
    boots: int = 0
    queries: int = 0  # the opener answered, and ratgdo had the time to decode it
    lost: list[str] = field(default_factory=list)
    unheard: int = 0
    cut: int = 0  # queries whose answer the next reset cut off
    unscored: int = 0
    other: int = 0  # lost packets that answer no query
    old: int = 0  # replies to queries from before the boot
    uncaptured: int = 0


@dataclass
class Sent:
    rolling: int
    packet: tuple[int, ...]  # command, nibble, byte1, byte2
    t: int
    re: int | None
    met: tuple[str, int] | None = None  # the ratgdo packet heard as it went out


def score_boot(ratgdo: list[str], fake: list[str], end: int | None, tally: Tally):
    """Add one boot: ratgdo's lines from its boot on, the fake's from the reset on, the next reset's time."""
    queries, received, garbled, paired = {}, set(), Counter(), False
    for text in ratgdo:
        if m := ENCODE.search(text):
            rolling, fixed, data = (int(x, 16) for x in m.groups())
            queries[rolling] = ((fixed >> 24) & 0xF00) | (data & 0xFF)
        elif m := RECEIVED.search(text):
            received.add(int(m[1], 16))
            paired = True
        elif m := DECODED.search(text):
            # with no `received` line before it, that one was garbled: the packet did arrive
            if not paired:
                cmd, byte2, byte1, nibble = (int(x, 16) for x in m.groups())
                garbled[cmd, nibble, byte1, byte2] += 1
            paired = False
    if not queries:
        fail("a boot with no packet from ratgdo: is its log at Verbose?")
    heard, sent, unlogged = {}, [], set()
    for text in fake:
        if m := HEARD.search(text):
            cmd = int(m[2], 16) if m[2] else 0x280
            if queries.get(int(m[1])) == cmd:
                heard[int(m[1])] = int(m[3])
            else:
                unlogged.add(int(m[1]))
            for reply in sent:
                if reply.met is None and 0 <= int(m[3]) - reply.t <= MEET_MS:
                    reply.met = (NAMES.get(cmd, hex(cmd)), int(m[3]) - reply.t)
        elif m := SENT.search(text):
            reply = Sent(
                int(m[1]),
                (int(m[2], 16), int(m[3]), int(m[4], 16), int(m[5], 16)),
                int(m[6]),
                int(m[7]) if m[7] else None,
            )
            if reply.re in unlogged:
                tally.unscored += 1
            elif reply.re is not None and reply.re not in heard:
                tally.old += 1
            elif heard and (end is None or end - reply.t > DECODE_MS):
                sent.append(reply)
    tally.boots += 1
    answered = set()
    for reply in sent:
        answers = reply.re is not None and REPLIES[queries[reply.re]] == reply.packet[0]
        if answers:
            answered.add(reply.re)
        if reply.rolling in received:
            continue
        if garbled[reply.packet] > 0:
            garbled[reply.packet] -= 1
            continue
        if not answers:
            tally.other += 1
            continue
        met = (
            f"ratgdo's {reply.met[0]} was heard {reply.met[1]} ms after it began"
            if reply.met
            else "no ratgdo packet near it"
        )
        tally.lost.append(
            f"boot {tally.boots}: {NAMES[reply.packet[0]]} sent {reply.t - heard[reply.re]} ms after the opener "
            f"heard {NAMES[queries[reply.re]]}; {met}"
        )
    asked = {rolling for rolling, cmd in queries.items() if cmd in REPLIES}
    tally.queries += len(answered)
    tally.unheard += len(asked - heard.keys())
    for rolling in asked & heard.keys() - answered:
        if end is not None and end - heard[rolling] <= REPLY_MS:
            tally.cut += 1
        else:
            tally.unscored += 1


def score(path: Path, tally: Tally) -> None:
    try:
        lines = path.read_text(errors="replace").splitlines()
    except OSError as err:
        fail(f"{path}: {err.strerror}")
    rows = [m.groups() for line in lines if (m := LINE.match(line))]
    tags = {tag for tag, _, text in rows if "[fake_secplus2" in text}
    resets = [
        (i, int(m[1])) for i, row in enumerate(rows) if (m := RESET.search(row[2]))
    ]
    if len(tags) != 1 or not resets:
        fail(f"{path}: no RATGDO RESET line from the fake opener")
    for n, (start, _) in enumerate(resets):
        stop, end = resets[n + 1] if n + 1 < len(resets) else (len(rows), None)
        window = rows[start:stop]
        ratgdo = [(i, *row) for i, row in enumerate(window) if row[0] not in tags]
        if any(kind == "SERIAL" for _, _, kind, _ in ratgdo):
            # the API log repeats what the capture has; the capture's end ends the boot
            ratgdo = [row for row in ratgdo if row[2] == "SERIAL"]
            window = window[: ratgdo[-1][0]]
        boots = [i for i, row in enumerate(ratgdo) if "Log initialized" in row[3]]
        if not boots:
            tally.uncaptured += 1
            continue
        if len(boots) > 1:
            fail(f"{path}: ratgdo booted {len(boots)} times after reset {n + 1}")
        score_boot(
            [row[3] for row in ratgdo[boots[0] :]],
            [text for tag, _, text in window if tag in tags],
            end,
            tally,
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--pr", type=Path, nargs="+", required=True)
    parser.add_argument("--main", type=Path, nargs="+", required=True)
    args = parser.parse_args()
    any_lost = unclear = False
    for name, paths in (("PR", args.pr), ("main", args.main)):
        tally = Tally()
        for path in paths:
            score(path, tally)
        if not tally.queries:
            fail(f"{name}: no answered query to score")
        any_lost |= bool(tally.lost or tally.unheard)
        unclear |= bool(tally.unscored)
        print(
            f"{name}: {len(tally.lost)} of {tally.queries} queries lost their reply, in {tally.boots} boots"
        )
        for text in tally.lost:
            print(f"  {text}")
        for n, what in (
            (tally.unheard, "queries the opener did not hear"),
            (tally.cut, "queries cut off by the next reset, not counted"),
            (
                tally.unscored,
                "queries with no answer sent, or missing from ratgdo's log",
            ),
            (tally.other, "lost packets that were no reply"),
            (tally.old, "replies to queries from before the boot, not counted"),
            (tally.uncaptured, "resets with no boot in the log, not scored"),
        ):
            if n:
                print(f"  {n} {what}")
    sys.exit(1 if any_lost else 2 if unclear else 0)


if __name__ == "__main__":
    main()
