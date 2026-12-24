"""Tests for the comment .github/workflows/missing-logs.yml posts."""

import os
from pathlib import Path
import re
import subprocess

import pytest
import yaml

ROOT = Path(__file__).parents[2]
README_LINK = "https://github.com/ratgdo/esphome-ratgdo#"


@pytest.fixture
def job() -> dict:
    """Return the workflow's only job."""
    text = (ROOT / ".github/workflows/missing-logs.yml").read_text()
    return yaml.safe_load(text)["jobs"]["ask"]


def test_only_the_missing_logs_label_asks(job: dict) -> None:
    """Other labels do not post the comment."""
    assert "github.event.label.name == 'missing-logs'" in job["if"]


def test_comment_goes_to_the_labeled_issue(job: dict, tmp_path: Path) -> None:
    """The step posts the whole message on the issue."""
    gh = tmp_path / "gh"
    gh.write_text('#!/bin/sh\nprintf "%s\\0" "$@" > "$OUT"\n')
    gh.chmod(0o755)
    out = tmp_path / "out"
    step = job["steps"][0]
    body = step["env"]["BODY"]
    env = {
        "PATH": f"{tmp_path}{os.pathsep}{os.environ['PATH']}",
        "OUT": str(out),
        "ISSUE": "87",
        "BODY": body,
    }

    subprocess.run(["bash", "-e", "-c", step["run"]], check=True, env=env)

    args = out.read_text().split("\0")[:-1]
    assert args == ["issue", "comment", "87", "--body", body]


def test_readme_links_have_a_heading(job: dict) -> None:
    """The README sections the comment links to exist."""
    body = job["steps"][0]["env"]["BODY"]
    headings = re.findall(r"^#+ (.+)$", (ROOT / "README.md").read_text(), re.MULTILINE)
    anchors = {heading.lower().replace(" ", "-") for heading in headings}

    linked = re.findall(re.escape(README_LINK) + r"([\w-]+)", body)

    assert linked
    assert anchors.issuperset(linked)
