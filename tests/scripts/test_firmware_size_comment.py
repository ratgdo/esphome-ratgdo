"""Tests for the script that posts a pull request's flash and RAM change."""

import json
from pathlib import Path

import pytest

from scripts import firmware_size_comment

OUTPUT = """\
RAM:   [====      ]  40.1% (used {ram} bytes from 81920 bytes)
Flash: [=====     ]  47.0% (used {flash} bytes from 1044464 bytes)
"""


class GitHub:
    """A repository whose pull request 7 is at commit abc: set its comments, read the calls.

    The first two calls ask for the pull requests and the comments, the next is the change.
    """

    def __init__(self) -> None:
        self.comments: list[dict] = []
        self.calls: list[tuple[str, ...]] = []

    def api(self, path: str, *args: str) -> str:
        answers = {
            "pulls?state=open&per_page=100": [
                {"number": 6, "head": {"sha": "other"}},
                {"number": 7, "head": {"sha": "abc"}},
            ],
            "issues/7/comments?per_page=100": self.comments,
        }
        self.calls.append((path, *args))
        return json.dumps(answers.get(path))


@pytest.fixture
def github(monkeypatch: pytest.MonkeyPatch) -> GitHub:
    fake = GitHub()
    monkeypatch.setattr(firmware_size_comment, "api", fake.api)
    return fake


@pytest.fixture
def sizes(tmp_path: Path) -> Path:
    """The files of two boards, of which the pull request changes one."""
    for board, side, flash, ram in (
        ("v32board", "base", 1258313, 69878),
        ("v32board", "pull", 1258313, 69878),
        ("v25iboard", "base", 491416, 32876),
        ("v25iboard", "pull", 491448, 32868),
    ):
        (tmp_path / board).mkdir(exist_ok=True)
        (tmp_path / board / f"{side}.txt").write_text(
            OUTPUT.format(flash=flash, ram=ram)
        )
    return tmp_path


BODY = """\
<!-- firmware-size -->
### Firmware size

| Board | Flash | RAM |
| --- | --- | --- |
| v25iboard | 491,448 (**+32**) | 32,868 (**-8**) |
| v32board | 1,258,313 (no change) | 69,878 (no change) |

Bytes used at abc, and the change from the base branch."""


def test_the_first_comment(github: GitHub, sizes: Path) -> None:
    github.comments = [
        {"id": 1, "user": {"login": "someone"}, "body": BODY},
        {"id": 2, "user": {"login": "github-actions[bot]"}, "body": "Another"},
    ]
    firmware_size_comment.main("abc", str(sizes))
    assert github.calls[2:] == [("issues/7/comments", "-f", f"body={BODY}")]


def test_a_later_run_updates_it(github: GitHub, sizes: Path) -> None:
    github.comments = [
        {"id": 3, "user": {"login": "github-actions[bot]"}, "body": BODY}
    ]
    firmware_size_comment.main("abc", str(sizes))
    assert github.calls[2:] == [
        ("issues/comments/3", "--method=PATCH", "-f", f"body={BODY}")
    ]


def test_nothing_for_a_commit_that_is_no_longer_the_newest(
    github: GitHub, sizes: Path
) -> None:
    firmware_size_comment.main("old", str(sizes))
    assert github.calls == [("pulls?state=open&per_page=100", "--paginate")]


def test_a_board_name_cannot_hold_markdown(tmp_path: Path) -> None:
    board = tmp_path / "[a](b) @c|"
    board.mkdir()
    (board / "base.txt").write_text(OUTPUT.format(flash=1, ram=1))
    (board / "pull.txt").write_text(OUTPUT.format(flash=1, ram=1))
    assert "| abc | 1 (no change)" in firmware_size_comment.comment("abc", tmp_path)
