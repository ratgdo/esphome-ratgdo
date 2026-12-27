#!/usr/bin/env python3
"""Put the release number into the board YAMLs, for the firmware the web installer offers."""

from pathlib import Path
import re
import sys

PROJECT_VERSION = re.compile(
    r'^(?P<project>  project:\n    name: \S+\n    version: )"[^"\n]*"$', re.MULTILINE
)


def set_release_version(content: str, release: str) -> str:
    """Return a board YAML with the release as its project version and in its comment."""
    content, count = PROJECT_VERSION.subn(
        rf'  comment: "Release v{release}"\n\g<project>"{release}"', content
    )
    if count != 1:
        raise ValueError(f"expected one project version, found {count}")
    return content


def main(root: Path, release: str) -> None:
    """Update every board YAML in root."""
    if not release.isdecimal():
        raise ValueError(f"not a release number: {release!r}")
    boards = sorted(root.glob("v*.yaml"))
    if not boards:
        raise ValueError(f"no board YAMLs in {root}")
    for board in boards:
        text = board.read_text(encoding="utf-8")
        board.write_text(set_release_version(text, release), encoding="utf-8")
        print(f"{board.name}: release {release}")


if __name__ == "__main__":
    main(Path(__file__).parent.parent, sys.argv[1])
