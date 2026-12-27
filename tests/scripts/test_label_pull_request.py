"""Tests for the script that labels a pull request by its type of change."""

from datetime import UTC, datetime, timedelta
import json
from pathlib import Path
import subprocess

import pytest

from scripts import label_pull_request
from scripts.label_pull_request import TYPES, ticked_types

TEMPLATE = (
    Path(__file__).parents[2] / ".github" / "PULL_REQUEST_TEMPLATE.md"
).read_text()


def tick(*labels: str) -> str:
    """Return the template with these types ticked."""
    lines = [
        line.replace("[ ]", "[x]")
        if line.endswith(tuple(f"`{n}`" for n in labels))
        else line
        for line in TEMPLATE.splitlines()
    ]
    return "\r\n".join(lines)


@pytest.fixture
def github(monkeypatch):
    """A pull request on GitHub: set its fields, then read the calls that change it."""

    class GitHub:
        def __init__(self) -> None:
            self.pull = {
                "number": 7,
                "user": {"type": "User"},
                "body": TEMPLATE,
                "labels": [],
                "head": {"sha": "abc"},
                "updated_at": datetime.now(UTC).isoformat(),
            }
            self.calls: list[tuple[str, ...]] = []
            self.status: dict[str, str] = {}
            self.query: tuple[str, ...] = ()

        def api(self, path: str, *args: str) -> str:
            if path == "statuses/abc":
                self.status = dict(arg.split("=", 1) for arg in args if arg != "-f")
            elif path != "pulls":
                self.calls.append((path, *args))
            else:
                self.query = args
            return json.dumps([self.pull])

    fake = GitHub()
    monkeypatch.setattr(label_pull_request, "api", fake.api)
    return fake


@pytest.mark.parametrize("name", TYPES)
def test_each_type_in_the_template_can_be_ticked(name: str) -> None:
    assert ticked_types(tick(name)) == [name]


def test_the_empty_template_has_no_type() -> None:
    assert ticked_types(TEMPLATE) == []


@pytest.mark.parametrize("box", ["[X]", "[ x]", "[x ]"])
def test_ways_to_tick(box: str) -> None:
    assert ticked_types(f"## Type of change\n* {box} Bug fix `bug`") == ["bug"]


@pytest.mark.parametrize(
    "body",
    [
        "<!--\n- [x] Bug fix `bug`\n-->",
        "- [x] Tested on a ratgdo board",
        "- [x] Says `hello`",
        "Fixes a `bug`",
    ],
)
def test_other_text_is_no_type(body: str) -> None:
    assert ticked_types(f"## Type of change\n{body}") == []


def test_ticks_in_other_sections_do_not_count() -> None:
    ticked = "- [x] Covers the `bug`\n"
    body = f"## Testing\n{ticked}\n{tick('maintenance')}\n## Notes\n{ticked}"
    assert ticked_types(body) == ["maintenance"]


def test_removes_the_label_when_the_tick_is_gone(github) -> None:
    github.pull["labels"] = [{"name": "secplus1"}, {"name": "bug"}]
    label_pull_request.main("someone:fix")
    assert github.calls == [("issues/7/labels/bug", "--method=DELETE")]
    assert github.status["state"] == "failure"


def test_adds_the_label(github) -> None:
    github.pull["body"] = tick("bug")
    github.pull["labels"] = [{"name": "secplus1"}]
    label_pull_request.main("someone:fix")
    assert github.calls == [("issues/7/labels", "-f", "labels[]=bug")]
    assert github.status == {
        "context": "Type of change",
        "state": "success",
        "description": "bug",
    }


def test_replaces_the_label_of_another_type(github) -> None:
    github.pull["body"] = tick("refactor")
    github.pull["labels"] = [{"name": "secplus1"}, {"name": "bug"}]
    label_pull_request.main("someone:fix")
    assert github.calls == [
        ("issues/7/labels/bug", "--method=DELETE"),
        ("issues/7/labels", "-f", "labels[]=refactor"),
    ]


def test_leaves_a_right_label_alone(github) -> None:
    github.pull["body"] = tick("bug")
    github.pull["labels"] = [{"name": "bug"}]
    label_pull_request.main("someone:fix")
    assert github.calls == []
    assert github.status["state"] == "success"


@pytest.mark.parametrize(
    ("body", "asks"),
    [
        (None, "Tick one"),
        (TEMPLATE, "Tick one"),
        (tick("bug", "refactor"), "not bug, refactor"),
        (tick(*TYPES), "Tick only one"),
    ],
)
def test_asks_for_exactly_one_type(github, body: str | None, asks: str) -> None:
    github.pull["body"] = body
    label_pull_request.main("someone:fix")
    assert github.calls == []
    assert github.status["state"] == "failure"
    assert asks in github.status["description"]
    assert len(github.status["description"]) <= 140  # GitHub's limit


def test_reads_only_the_pull_requests_of_a_branch(github) -> None:
    label_pull_request.main("someone:fix")
    assert "head=someone:fix" in github.query


def test_reads_every_open_pull_request_without_a_branch(github) -> None:
    label_pull_request.main()
    assert not any(arg.startswith("head=") for arg in github.query)
    assert github.status["state"] == "failure"


@pytest.mark.parametrize(("hours", "checked"), [(1, True), (3, False)])
def test_the_hourly_pass_skips_older_ones(github, hours: int, checked: bool) -> None:
    updated = datetime.now(UTC) - timedelta(hours=hours)
    github.pull["updated_at"] = updated.isoformat()
    label_pull_request.main(updated_hours=2)
    assert bool(github.status) is checked


def test_bots_pass_without_a_label(github) -> None:
    github.pull["user"] = {"type": "Bot"}
    github.pull["body"] = "Bumps actions/checkout"
    label_pull_request.main("someone:fix")
    assert github.calls == []
    assert github.status["state"] == "success"


def test_api_asks_gh_about_this_repository(monkeypatch) -> None:
    commands = []

    def run(command: tuple[str, ...], **_: object) -> subprocess.CompletedProcess:
        commands.append(command)
        return subprocess.CompletedProcess(command, 0, "[]")

    monkeypatch.setattr(label_pull_request.subprocess, "run", run)
    assert label_pull_request.api("pulls", "--paginate") == "[]"
    assert commands == [
        ("gh", "api", "repos/ratgdo/esphome-ratgdo/pulls", "--paginate")
    ]
