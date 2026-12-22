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


def problem_with(ticked: list[str]) -> str | None:
    """Return what the author has to change, None when exactly one type is ticked."""
    if len(ticked) == 1:
        return None
    if not ticked:
        return 'Tick one "Type of change" from the pull request template in the description'
    return f'Tick only one "Type of change" in the description, not {", ".join(ticked)}'


def label(pull: dict) -> None:
    """Give a pull request the label of its type, and set the status of its newest commit."""
    ticked = ticked_types(pull["body"] or "")
    is_bot = pull["user"]["type"] == "Bot"
    problem = None if is_bot else problem_with(ticked)
    description = "Not needed from a bot" if is_bot else problem or ticked[0]
    if not is_bot:
        labels = f"issues/{pull['number']}/labels"
        current = {item["name"] for item in pull["labels"]}
        # Two ticks say no more than none: no type label then
        wanted = set() if problem else set(ticked)
        for name in sorted(current.intersection(TYPES) - wanted):
            api(f"{labels}/{name}", "--method=DELETE")
        for name in wanted - current:
            api(labels, "-f", f"labels[]={name}")
    api(
        f"statuses/{pull['head']['sha']}",
        "-f",
        "context=Type of change",
        "-f",
        f"state={'failure' if problem else 'success'}",
        "-f",
        f"description={description}",
    )


def main(head: str) -> None:
    """Label the open pull requests from this branch, given as owner:branch."""
    # Read now, not from the event: the description may have changed since
    for pull in json.loads(
        api("pulls", "--method=GET", "-f", "state=open", "-f", f"head={head}")
    ):
        label(pull)


if __name__ == "__main__":
    main(sys.argv[1])
