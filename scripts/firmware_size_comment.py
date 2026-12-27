"""Post on a pull request how it changes the flash and RAM of the boards that CI measured.

Run it as a module: python3 -m scripts.firmware_size_comment <commit> <folder of sizes>
"""

import json
from pathlib import Path
import re
import sys

from scripts.label_pull_request import api

MARKER = "<!-- firmware-size -->"
# What ESPHome prints at the end of a build
USED = re.compile(
    r"^(?P<memory>Flash|RAM): .*\(used (?P<used>\d+) bytes from \d+ bytes\)$",
    re.MULTILINE | re.ASCII,
)
MEMORIES = ("Flash", "RAM")


def read_sizes(path: Path) -> dict[str, int]:
    """Return the bytes used of each memory."""
    return {
        match["memory"]: int(match["used"])
        for match in USED.finditer(path.read_text(encoding="utf-8"))
    }


def cell(base: int, pull: int) -> str:
    """Return a size and how it changed."""
    change = f"**{pull - base:+,}**" if pull != base else "no change"
    return f"{pull:,} ({change})"


def comment(sha: str, folder: Path) -> str:
    """Return the comment for a folder with one folder per board."""
    lines = [
        MARKER,
        "### Firmware size",
        "",
        f"| Board | {' | '.join(MEMORIES)} |",
        "| --- | --- | --- |",
    ]
    for board in sorted(folder.iterdir()):
        base, pull = (read_sizes(board / f"{side}.txt") for side in ("base", "pull"))
        # A fork can choose the name, so keep Markdown out of it
        name = re.sub(r"\W", "", board.name)
        cells = [cell(base[memory], pull[memory]) for memory in MEMORIES]
        lines.append(f"| {name} | {' | '.join(cells)} |")
    lines += ["", f"Bytes used at {sha}, and the change from the base branch."]
    return "\n".join(lines)


def main(sha: str, folder: str) -> None:
    """Post the sizes on the pull requests whose newest commit this is, replacing an earlier comment."""
    body = comment(sha, Path(folder))
    pulls = json.loads(api("pulls?state=open&per_page=100", "--paginate"))
    for number in (pull["number"] for pull in pulls if pull["head"]["sha"] == sha):
        comments = json.loads(
            api(f"issues/{number}/comments?per_page=100", "--paginate")
        )
        own = [
            old["id"]
            for old in comments
            if old["user"]["login"] == "github-actions[bot]"
            and old["body"].startswith(MARKER)
        ]
        if own:
            api(f"issues/comments/{own[0]}", "--method=PATCH", "-f", f"body={body}")
        else:
            api(f"issues/{number}/comments", "-f", f"body={body}")


if __name__ == "__main__":
    main(*sys.argv[1:])
