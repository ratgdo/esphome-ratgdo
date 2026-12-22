"""Tests for the script that labels a pull request by its type of change."""

import json
from pathlib import Path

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
        pull = {"user": {"type": "User"}, "body": TEMPLATE, "labels": []}
        calls: list[tuple[str, ...]] = []

        def api(self, path: str, *args: str) -> str:
            if args:
                self.calls.append((path, *args))
            return json.dumps(self.pull)

    fake = GitHub()
    fake.pull = dict(fake.pull)
    fake.calls = []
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
    assert label_pull_request.main(7)
    assert github.calls == [("issues/7/labels/bug", "--method=DELETE")]


def test_adds_the_label(github) -> None:
    github.pull["body"] = tick("bug")
    github.pull["labels"] = [{"name": "secplus1"}]
    assert label_pull_request.main(7) is None
    assert github.calls == [("issues/7/labels", "-f", "labels[]=bug")]


def test_replaces_the_label_of_another_type(github) -> None:
    github.pull["body"] = tick("refactor")
    github.pull["labels"] = [{"name": "secplus1"}, {"name": "bug"}]
    assert label_pull_request.main(7) is None
    assert github.calls == [
        ("issues/7/labels/bug", "--method=DELETE"),
        ("issues/7/labels", "-f", "labels[]=refactor"),
    ]


def test_leaves_a_right_label_alone(github) -> None:
    github.pull["body"] = tick("bug")
    github.pull["labels"] = [{"name": "bug"}]
    assert label_pull_request.main(7) is None
    assert github.calls == []


@pytest.mark.parametrize(
    ("body", "found"),
    [
        (None, "none is ticked"),
        (TEMPLATE, "none is ticked"),
        (tick("bug", "refactor"), "found bug, refactor"),
    ],
)
def test_asks_for_exactly_one_type(github, body: str | None, found: str) -> None:
    github.pull["body"] = body
    assert found in label_pull_request.main(7)
    assert github.calls == []


def test_skips_bots(github) -> None:
    github.pull["user"] = {"type": "Bot"}
    github.pull["body"] = "Bumps actions/checkout"
    assert label_pull_request.main(7) is None
    assert github.calls == []
