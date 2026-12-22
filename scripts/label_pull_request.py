#!/usr/bin/env python3
"""Label a pull request with the "Type of change" ticked in its description."""

import json
import re
import subprocess
import sys

REPO = "ratgdo/esphome-ratgdo"

# The labels in .github/PULL_REQUEST_TEMPLATE.md
TYPES = (
    "breaking-change",
    "enhancement",
    "bug",
    "refactor",
    "documentation",
    "maintenance",
)
HEADING = "## Type of change"
COMMENT = re.compile(r"<!--.*?-->", re.DOTALL)
TICKED = re.compile(
    r"^[ \t]*[-*][ \t]*\[[ \t]*x[ \t]*\].*`(?P<label>[a-z-]+)`[ \t]*\r?$",
    re.MULTILINE | re.IGNORECASE,
)


def ticked_types(body: str) -> list[str]:
    """Return the types ticked under the description's "Type of change" heading."""
    _, _, section = COMMENT.sub("", body).partition(HEADING)
    section, _, _ = section.partition("\n## ")
    ticked = {match["label"] for match in TICKED.finditer(section)}
    return [name for name in TYPES if name in ticked]


def api(path: str, *args: str) -> str:
    """Call the GitHub API and return its answer."""
    command = ("gh", "api", f"repos/{REPO}/{path}", *args)
    return subprocess.run(command, check=True, stdout=subprocess.PIPE, text=True).stdout


def main(number: int) -> str | None:
    """Label the pull request; return what is wrong with its description, if anything."""
    # Read now, not from the event: the description may have changed since
    pull = json.loads(api(f"pulls/{number}"))
    if pull["user"]["type"] == "Bot":
        return None
    ticked = ticked_types(pull["body"] or "")
    current = {label["name"] for label in pull["labels"]}
    # Two ticks say no more than none: no type label then
    wanted = set(ticked) if len(ticked) == 1 else set()
    for name in sorted(current.intersection(TYPES) - wanted):
        api(f"issues/{number}/labels/{name}", "--method=DELETE")
    if not wanted:
        found = f"found {', '.join(ticked)}" if ticked else "none is ticked"
        return (
            'Tick exactly one "Type of change" in the description of the pull request'
            f" ({found}). The list is in .github/PULL_REQUEST_TEMPLATE.md"
        )
    if not wanted <= current:
        api(f"issues/{number}/labels", "-f", f"labels[]={ticked[0]}")
    return None


if __name__ == "__main__":
    if problem := main(int(sys.argv[1])):
        print(f"::error::{problem}")
        sys.exit(1)
