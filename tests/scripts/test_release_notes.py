"""Tests for the release notes script."""

import json
import subprocess

import pytest

from scripts import release_notes
from scripts.release_notes import Change, previous_tag, render

COMPONENT = ("components/ratgdo/ratgdo.cpp",)
DOCS = ("README.md",)


def change(number: int, title: str, files: tuple[str, ...], *labels: str) -> Change:
    """Return a merged pull request by a contributor."""
    return Change(
        "0123456789", f"{title} (#{number})", files, "someone", frozenset(labels)
    )


def headings(notes: str) -> list[str]:
    """Return the section headings in order."""
    return [
        line for line in notes.splitlines() if line.startswith(("### ", "<summary>"))
    ]


@pytest.mark.parametrize(
    ("path", "expected"),
    [
        ("components/ratgdo/__init__.py", True),
        ("base_secplusv1.yaml", True),
        ("v32board.yaml", True),
        ("static/v32board.yaml", True),
        ("static/customized_examples/party_mode.yaml", False),
        ("static/index.html", False),
        (".pre-commit-config.yaml", False),
        (".github/dependabot.yaml", False),
        ("tests/door_control/door.py", False),
        ("README.md", False),
    ],
)
def test_is_firmware(path: str, expected: bool) -> None:
    assert release_notes.is_firmware(path) is expected


def test_previous_tag_is_the_newest_release_below_this_one() -> None:
    assert previous_tag(["v999", "v3107", "v3038", "v3200", "vnext"], 3107) == "v3038"


def test_no_previous_tag_before_the_first_release() -> None:
    assert previous_tag(["v12"], 12) is None


def test_sections_come_from_labels_then_files() -> None:
    notes = render(
        [
            change(1, "Tidy", COMPONENT, "refactor"),
            change(2, "Docs", DOCS),
            change(3, "Fix", COMPONENT, "bug", "secplus1"),
            change(4, "Add", COMPONENT, "enhancement"),
            change(5, "Rename", COMPONENT, "bug", "breaking-change"),
            change(6, "Comment", COMPONENT, "documentation"),
        ],
        "v1",
        2,
        "abc",
    )
    assert headings(notes) == [
        "### Breaking changes",
        "### New features and improvements",
        "### Bug fixes",
        "### Firmware changes",
        "<summary>Docs, tests and tools (2)</summary>",
    ]
    assert "### Breaking changes\n\n- #5 - Rename (@someone)\n" in notes


def test_a_direct_commit_shows_its_hash() -> None:
    commit = Change("0123456789", "Fix a typo", DOCS)
    assert commit.line == "- 01234567 - Fix a typo"


def test_an_issue_number_adds_no_author() -> None:
    commit = Change("0123456789", "Fix a typo (#7)", DOCS)
    assert release_notes.add_pull_requests([commit], {"7": {}}) == [commit]


def test_a_rebuild_says_nothing_changed() -> None:
    notes = render([], "v1", 2, "abc")
    assert "No code changes" in notes
    assert "releases/tag/v1" in notes


@pytest.fixture
def repo(tmp_path, monkeypatch) -> None:
    """A repository with a release and two merged pull requests after it."""
    monkeypatch.chdir(tmp_path)

    def git(*args: str) -> None:
        subprocess.run(
            ("git", "-c", "user.name=t", "-c", "user.email=t@example.com", *args),
            check=True,
            capture_output=True,
        )

    git("init", "-b", "main")
    git("commit", "--allow-empty", "-m", "Old (#1)")
    git("tag", "v10")
    (tmp_path / "README.md").write_text("a")
    (tmp_path / "v32board.yaml").write_text("a")
    git("add", "README.md", "v32board.yaml")
    git("commit", "-m", 'Say "hi" (#2)', "-m", "A body")
    (tmp_path / "README.md").write_text("b")
    git("commit", "-m", "Explain it (#3)", "README.md")


def test_main_lists_the_commits_since_the_last_release(
    repo, monkeypatch, capsys
) -> None:
    run = release_notes.run
    asked = []

    def fake_run(*command: str) -> str:
        if command[0] == "git":
            return run(*command)
        asked.append(command[-1])
        user = {"login": "someone", "__typename": "User"}
        bot = {"login": "dependabot", "__typename": "Bot"}
        pulls = {
            "pr2": {"author": user, "labels": {"nodes": []}},
            "pr3": {"author": bot, "labels": {"nodes": [{"name": "bug"}]}},
        }
        return json.dumps({"data": {"repository": pulls}})

    monkeypatch.setattr(release_notes, "run", fake_run)
    release_notes.main(11, "HEAD")
    notes = capsys.readouterr().out
    assert "### Bug fixes\n\n- #3 - Explain it (@dependabot[bot])\n" in notes
    assert '### Firmware changes\n\n- #2 - Say "hi" (@someone)\n' in notes
    assert "#1 " not in notes
    assert len(asked) == 1


def test_the_first_release_lists_no_commits(repo, capsys) -> None:
    release_notes.main(10, "HEAD")
    notes = capsys.readouterr().out
    assert "#2 " not in notes
    assert "Built from commit HEAD" in notes


def test_main_writes_the_notes_when_github_does_not_answer(
    repo, monkeypatch, capsys
) -> None:
    run = release_notes.run

    def fake_run(*command: str) -> str:
        if command[0] == "git":
            return run(*command)
        raise subprocess.CalledProcessError(1, command, stderr="HTTP 502")

    monkeypatch.setattr(release_notes, "run", fake_run)
    release_notes.main(11, "HEAD")
    out = capsys.readouterr()
    assert '- #2 - Say "hi"\n' in out.out
    assert "HTTP 502" in out.err
