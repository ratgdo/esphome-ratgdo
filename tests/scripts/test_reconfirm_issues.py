"""Tests for scripts/reconfirm_issues.py."""

from datetime import UTC, datetime, timedelta
import json
import subprocess
from typing import Any

import pytest

from scripts import reconfirm_issues as ri

NOW = datetime(2026, 12, 21, 12, tzinfo=UTC)
REPO = "owner/repo"


def ago(days: float) -> str:
    return (NOW - timedelta(days=days)).strftime("%Y-%m-%dT%H:%M:%SZ")


def comment(days: float, body: str = "hi", login: str = "user", kind: str = "User"):
    return {
        "event": "commented",
        "created_at": ago(days),
        "body": body,
        "user": {"login": login, "type": kind},
    }


def bot(days: float, step: str):
    return comment(days, f"text\n\n{ri.marker(step)}", ri.BOT_LOGIN, "Bot")


def event(days: float, name: str):
    return {"event": name, "created_at": ago(days), "actor": {"login": "user"}}


def labeled(days: float, name: str):
    return {**event(days, "labeled"), "label": {"name": name}}


def make_issue(number: int = 1, days: float = 400, **changes: Any) -> dict[str, Any]:
    return {
        "number": number,
        "state": "open",
        "created_at": ago(days),
        "locked": False,
        "type": {"name": "Bug"},
        "author_association": "NONE",
        "labels": [],
        **changes,
    }


class FakeGitHub:
    """Stands in for the gh command: serves pages and records writes."""

    def __init__(self) -> None:
        self.issue_pages: list[list[dict[str, Any]]] = []
        self.timelines: dict[int, list[list[dict[str, Any]]]] = {}
        self.reads: list[list[str]] = []
        self.writes: list[tuple[str, dict[str, Any]]] = []
        self.fail_on: set[str] = set()
        self.changed: dict[int, dict[str, Any]] = {}

    def run(self, command: list[str], **kwargs: Any) -> subprocess.CompletedProcess:
        assert command[:2] == ["gh", "api"]
        path = next(arg for arg in command if arg.startswith("repos/"))
        if path in self.fail_on:
            raise subprocess.CalledProcessError(1, command)
        if kwargs["input"] is not None:
            self.writes.append((path, json.loads(kwargs["input"])))
            return subprocess.CompletedProcess(command, 0, "{}")
        if "?" not in path:
            number = int(path.split("/")[4])
            issue = make_issue(number, **self.changed.get(number, {}))
            return subprocess.CompletedProcess(command, 0, json.dumps(issue))
        self.reads.append(command)
        pages = self.issue_pages
        if "/timeline" in path:
            pages = self.timelines[int(path.split("/")[4])]
        return subprocess.CompletedProcess(command, 0, json.dumps(pages))


@pytest.fixture
def github(monkeypatch: pytest.MonkeyPatch) -> FakeGitHub:
    fake = FakeGitHub()
    monkeypatch.setattr(ri.subprocess, "run", fake.run)
    monkeypatch.setattr(ri.time, "sleep", lambda _: None)
    return fake


def run(limit: int = 10) -> int:
    return ri.run(REPO, NOW, dry_run=False, limit=limit, per_page=100)


@pytest.mark.parametrize(
    ("timeline", "expected"),
    [
        pytest.param([], ri.ASK, id="never-commented"),
        pytest.param([comment(181)], ri.ASK, id="quiet"),
        pytest.param([comment(179)], None, id="recent-comment"),
        pytest.param([comment(200), labeled(1, "bug")], ri.ASK, id="label-ignored"),
        pytest.param([comment(200), labeled(1, "missing-logs")], None, id="logs-asked"),
        pytest.param(
            [bot(60, ri.ASK), bot(30, ri.WARN), labeled(5, "missing-logs")],
            None,
            id="warned-then-logs-asked",
        ),
        pytest.param(
            [comment(200), comment(1, login="other[bot]", kind="Bot")],
            ri.ASK,
            id="other-bot-ignored",
        ),
        pytest.param(
            [comment(200), comment(1, login=ri.BOT_LOGIN, kind="Bot")],
            ri.ASK,
            id="other-workflow-ignored",
        ),
        pytest.param([bot(29, ri.ASK)], None, id="asked-waiting"),
        pytest.param([bot(30, ri.ASK)], ri.WARN, id="asked-unanswered"),
        pytest.param([bot(40, ri.ASK), comment(35)], None, id="asked-answered"),
        pytest.param([bot(60, ri.ASK), bot(29, ri.WARN)], None, id="warned-waiting"),
        pytest.param(
            [bot(60, ri.ASK), bot(30, ri.WARN)], ri.CLOSE, id="warned-unanswered"
        ),
        pytest.param(
            [bot(60, ri.ASK), bot(30, ri.WARN), comment(5)], None, id="warned-answered"
        ),
        pytest.param(
            [bot(400, ri.ASK), comment(190)], ri.ASK, id="asked-again-after-answer"
        ),
        pytest.param(
            [bot(60, ri.WARN), bot(20, ri.CLOSE), event(5, "reopened")],
            None,
            id="reopened",
        ),
        pytest.param(
            [comment(200), comment(35, ri.marker(ri.ASK))],
            None,
            id="quoted-marker-is-a-comment",
        ),
        pytest.param(
            [{**comment(10), "user": None}], None, id="deleted-account-counts"
        ),
    ],
)
def test_due_step(timeline: list[dict[str, Any]], expected: str | None) -> None:
    step, since = ri.last_step(ago(400), timeline)
    assert ri.next_step(step, since, NOW) == expected


@pytest.mark.parametrize(
    "changes",
    [
        pytest.param({"pull_request": {}}, id="pull-request"),
        pytest.param({"locked": True}, id="locked"),
        pytest.param({"type": {"name": "Feature"}}, id="feature"),
        pytest.param({"type": {"name": "Task"}}, id="task"),
        pytest.param({"author_association": "MEMBER"}, id="maintainer"),
        pytest.param({"labels": [{"name": "keep-open"}]}, id="keep-open"),
    ],
)
def test_skipped_issue(changes: dict[str, Any]) -> None:
    assert not ri.is_candidate(make_issue(**changes))


@pytest.mark.parametrize(
    "changes",
    [
        pytest.param({}, id="bug"),
        pytest.param({"type": {"name": "Support"}}, id="support"),
        pytest.param({"type": None}, id="no-type"),
        pytest.param({"labels": [{"name": "secplus2"}]}, id="other-label"),
    ],
)
def test_candidate_issue(changes: dict[str, Any]) -> None:
    assert ri.is_candidate(make_issue(**changes))


def test_reads_every_page(github: FakeGitHub) -> None:
    """An issue on page two is asked, and an answer on page two counts."""
    github.issue_pages = [[make_issue(1)], [make_issue(2)]]
    github.timelines = {1: [[comment(300)], [comment(3)]], 2: [[], []]}
    assert run() == 0
    assert [path for path, _ in github.writes] == [f"repos/{REPO}/issues/2/comments"]
    assert len(github.reads) == 3
    assert all({"--paginate", "--slurp"} <= set(read) for read in github.reads)


@pytest.mark.parametrize("step", [ri.ASK, ri.WARN, ri.CLOSE])
@pytest.mark.parametrize("wanted", ["ratgdo", "ESPHome", "release", "SHA", "board"])
def test_every_message_asks_for_versions_and_board(step: str, wanted: str) -> None:
    assert wanted in ri.MESSAGES[step]


def test_ask_posts_one_comment(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[]]}
    assert run() == 0
    [(path, payload)] = github.writes
    assert path == f"repos/{REPO}/issues/1/comments"
    assert "still happen" in payload["body"]
    assert payload["body"].endswith(ri.marker(ri.ASK))


def test_warning_names_the_closing_date(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[bot(31, ri.ASK)]]}
    assert run() == 0
    [(_, payload)] = github.writes
    assert "after January 20, 2027" in payload["body"]
    assert payload["body"].endswith(ri.marker(ri.WARN))


def test_close_comments_then_closes(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[bot(61, ri.ASK), bot(31, ri.WARN)]]}
    assert run() == 0
    [(comment_path, payload), close] = github.writes
    assert comment_path == f"repos/{REPO}/issues/1/comments"
    assert payload["body"].endswith(ri.marker(ri.CLOSE))
    assert close == (
        f"repos/{REPO}/issues/1",
        {"state": "closed", "state_reason": "not_planned"},
    )


def test_failed_close_is_retried_without_a_second_comment(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[bot(31, ri.WARN), bot(1, ri.CLOSE)]]}
    assert run() == 0
    assert [path for path, _ in github.writes] == [f"repos/{REPO}/issues/1"]


@pytest.mark.parametrize(
    "changes",
    [
        pytest.param({"labels": [{"name": "keep-open"}]}, id="labeled"),
        pytest.param({"state": "closed"}, id="closed"),
    ],
)
def test_change_during_the_run_is_respected(
    github: FakeGitHub, changes: dict[str, Any]
) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[bot(61, ri.ASK), bot(31, ri.WARN)]]}
    github.changed = {1: changes}
    assert run() == 0
    assert github.writes == []


def test_limit(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue(n) for n in (1, 2, 3)]]
    github.timelines = {n: [[]] for n in (1, 2, 3)}
    assert run(limit=2) == 0
    assert len(github.writes) == 2


def test_new_issue_timeline_is_not_read(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue(days=10)]]
    assert run() == 0
    assert len(github.reads) == 1


def test_one_failure_does_not_stop_the_rest(github: FakeGitHub) -> None:
    github.issue_pages = [[make_issue(1), make_issue(2)]]
    github.timelines = {1: [[]], 2: [[]]}
    github.fail_on = {f"repos/{REPO}/issues/1/comments"}
    assert run() == 1
    assert [path for path, _ in github.writes] == [f"repos/{REPO}/issues/2/comments"]


def test_main_reads_its_arguments(
    github: FakeGitHub, capsys: pytest.CaptureFixture[str]
) -> None:
    github.issue_pages = [[make_issue()]]
    github.timelines = {1: [[]]}
    assert ri.main(["--repo", REPO, "--dry-run"]) == 0
    assert "1 issues due" in capsys.readouterr().out
    assert github.writes == []


def test_main_needs_a_repository(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.delenv("GITHUB_REPOSITORY", raising=False)
    with pytest.raises(SystemExit):
        ri.main([])
    assert "--repo or GITHUB_REPOSITORY is required" in capsys.readouterr().err
