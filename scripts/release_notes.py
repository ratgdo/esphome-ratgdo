#!/usr/bin/env python3
"""Write a release's notes: the pull requests merged since the release before it."""

from dataclasses import dataclass, replace
import json
import re
import subprocess
import sys

REPO = "ratgdo/esphome-ratgdo"
URL = f"https://github.com/{REPO}"
TAG = re.compile(r"v(\d+)")
# The board YAMLs are in static/, with symlinks to them at the root; the base YAMLs are at the root
BOARD_YAML = re.compile(r"(static/)?[^./][^/]*\.yaml")
PR_SUBJECT = re.compile(r"(?P<title>.*) \(#(?P<number>\d+)\)")

FIRMWARE = "Firmware changes"
OTHER = "Docs, tests and tools"

# A label puts a pull request in its section; the first label that matches wins. Any other pull
# request goes by the files it changed
LABEL_SECTIONS = {
    "breaking-change": "Breaking changes",
    "enhancement": "New features and improvements",
    "bug": "Bug fixes",
    "documentation": OTHER,
    "maintenance": OTHER,
    "dependencies": OTHER,
}
SECTIONS = (
    "Breaking changes",
    "New features and improvements",
    "Bug fixes",
    FIRMWARE,
    OTHER,
)

# GitHub answers about this many pull requests in one query
BATCH = 50


@dataclass(frozen=True)
class Change:
    """One commit on main, with what GitHub knows of its pull request."""

    sha: str
    subject: str
    files: tuple[str, ...]
    author: str = ""
    labels: frozenset[str] = frozenset()

    @property
    def number(self) -> str:
        """The number of its pull request, empty for a direct commit."""
        match = PR_SUBJECT.fullmatch(self.subject)
        return match["number"] if match else ""

    @property
    def section(self) -> str:
        """The section of the notes this change belongs in."""
        for label, section in LABEL_SECTIONS.items():
            if label in self.labels:
                return section
        return FIRMWARE if any(map(is_firmware, self.files)) else OTHER

    @property
    def line(self) -> str:
        """This change's line in the notes."""
        by = f" (@{self.author})" if self.author else ""
        if match := PR_SUBJECT.fullmatch(self.subject):
            return f"- #{match['number']} - {match['title']}{by}"
        return f"- {self.sha[:8]} - {self.subject}{by}"


def is_firmware(path: str) -> bool:
    """Tell whether a file can change the firmware: the component and the board YAMLs."""
    return path.startswith("components/") or bool(BOARD_YAML.fullmatch(path))


def previous_tag(tags: list[str], release: int) -> str | None:
    """Return the newest release tag below this release."""
    numbers = [int(m[1]) for tag in tags if (m := TAG.fullmatch(tag))]
    older = [number for number in numbers if number < release]
    return f"v{max(older)}" if older else None


def parse_log(log: str) -> list[Change]:
    """Read the output of git log in the format changes_since() asks for."""
    changes = []
    for entry in log.split("\x1e")[1:]:
        header, _, files = entry.partition("\n")
        sha, subject = header.split("\x1f")
        changes.append(Change(sha, subject, tuple(files.split("\n")[1:-1])))
    return changes


def add_pull_requests(changes: list[Change], pulls: dict[str, dict]) -> list[Change]:
    """Fill in the author and labels of each change's pull request, by its number."""
    result = []
    for change in changes:
        pull = pulls.get(change.number)
        if not pull:
            result.append(change)
            continue
        # A deleted account has no author
        author = pull["author"] or {"login": "ghost", "__typename": "User"}
        bot = "[bot]" if author["__typename"] == "Bot" else ""
        labels = frozenset(label["name"] for label in pull["labels"]["nodes"])
        result.append(replace(change, author=author["login"] + bot, labels=labels))
    return result


def render(changes: list[Change], previous: str | None, release: int, sha: str) -> str:
    """Return the notes as Markdown."""
    lines = ["## What's changed", ""]
    if previous:
        compare = f"{URL}/compare/{previous}...v{release}"
        lines += [
            (
                f"Changes since [{previous}]({URL}/releases/tag/{previous})"
                f" ([full diff]({compare}))"
            ),
            "",
        ]
    if not changes:
        lines += ["No code changes; the firmware was built again.", ""]
    for section in SECTIONS:
        entries = [change.line for change in changes if change.section == section]
        if not entries:
            continue
        if section == OTHER:
            lines += [
                f"<details>\n<summary>{section} ({len(entries)})</summary>",
                "",
                *entries,
                "",
                "</details>",
                "",
            ]
        else:
            lines += [f"### {section}", "", *entries, ""]
    lines.append(f"Built from commit {sha}")
    return "\n".join(lines) + "\n"


def run(*command: str) -> str:
    """Run a command and return what it printed."""
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


def changes_since(previous: str | None, sha: str) -> list[Change]:
    """Return the commits after the previous release, newest first."""
    if previous is None:
        return []
    return parse_log(
        run(
            "git",
            "log",
            "--first-parent",
            "--diff-merges=first-parent",
            "--no-renames",
            "--name-only",
            "--format=%x1e%H%x1f%s%n",
            f"{previous}..{sha}",
        )
    )


def pull_requests(numbers: list[str]) -> dict[str, dict]:
    """Return the author and labels of each pull request, by its number.

    Asks for each one by number: a search for merged pull requests leaves some out. The number at
    the end of a direct commit may be an issue's; its answer is empty.
    """
    owner, name = REPO.split("/")
    pulls = {}
    for start in range(0, len(numbers), BATCH):
        fields = " ".join(
            f"pr{number}: issueOrPullRequest(number: {number}) {{ ... on PullRequest"
            " { author { login __typename } labels(first: 20) { nodes { name } } } }"
            for number in numbers[start : start + BATCH]
        )
        query = f'{{ repository(owner: "{owner}", name: "{name}") {{ {fields} }} }}'
        answer = json.loads(run("gh", "api", "graphql", "-f", f"query={query}"))
        for key, pull in answer["data"]["repository"].items():
            pulls[key.removeprefix("pr")] = pull
    return pulls


def main(release: int, sha: str) -> None:
    """Print the notes for a release of a commit."""
    previous = previous_tag(run("git", "tag", "--merged", sha).split(), release)
    changes = changes_since(previous, sha)
    try:
        numbers = [change.number for change in changes if change.number]
        changes = add_pull_requests(changes, pull_requests(numbers))
    except (subprocess.CalledProcessError, ValueError, KeyError, TypeError) as err:
        # The firmware is published by now: a release without names beats none
        details = getattr(err, "stderr", None) or repr(err)
        print(f"::warning::No pull request details: {details}", file=sys.stderr)
    print(render(changes, previous, release, sha), end="")


if __name__ == "__main__":
    main(int(sys.argv[1]), sys.argv[2])
